#include "rover_behaviors/safety_monitor_node.hpp"

#include <chrono>
#include <cmath>
#include <string>
#include <rclcpp_components/register_node_macro.hpp>

namespace rover_behaviors
{

using rover_interfaces::msg::HitEvent;

SafetyMonitorNode::SafetyMonitorNode(const rclcpp::NodeOptions & options)
: Node("safety_monitor", options),
  calib_start_(0, 0, RCL_ROS_TIME), last_cmd_time_(0, 0, RCL_ROS_TIME), last_obstacle_time_(0, 0, RCL_ROS_TIME),
  hit_until_(0, 0, RCL_ROS_TIME), stall_since_(0, 0, RCL_ROS_TIME)
{
  input_timeout_ = declare_parameter<double>("input_timeout", 0.5);  // s
  hit_hold_ = declare_parameter<double>("hit_hold", 0.4);            // s full stop after a hit
  calib_time_ = declare_parameter<double>("calib_time", 2.0);        // s, robot still
  stall_time_ = declare_parameter<double>("stall_time", 1.2);        // s turn commanded, no rotation
  stall_rate_ = declare_parameter<double>("stall_rate", 0.15);       // rad/s below this = not turning
  up_axis_ = declare_parameter<std::string>("imu_up_axis", "+y");    // robot axes in phone axes
  fwd_axis_ = declare_parameter<std::string>("imu_forward_axis", "-z");
  right_axis_ = declare_parameter<std::string>("imu_right_axis", "+x");
  hit_threshold_ = declare_parameter<double>("hit_threshold", 6.0);  // m/s^2 horizontal jump = hit
  settle_time_ = declare_parameter<double>("settle_time", 0.5);      // s ignore spikes after a motion change
  forward_stuck_time_ = declare_parameter<double>("forward_stuck_time", 2.0);  // s driving, image static
  motion_min_ = declare_parameter<double>("motion_min", 1.2);        // image_motion below = not moving
  const double rate = declare_parameter<double>("rate", 20.0);       // Hz

  cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>("cmd_vel_in", 10,
      [this](geometry_msgs::msg::Twist::ConstSharedPtr m) {cmd_in_ = *m; last_cmd_time_ = now();});
  obstacle_sub_ = create_subscription<std_msgs::msg::Bool>("obstacle_ahead", 10,
      [this](std_msgs::msg::Bool::ConstSharedPtr m) {obstacle_ = m->data; last_obstacle_time_ = now();});
  motion_sub_ = create_subscription<std_msgs::msg::Float32>("image_motion", 10,
      [this](std_msgs::msg::Float32::ConstSharedPtr m) {
        motion_avg_ = 0.1 * m->data + 0.9 * motion_avg_;   // ~1 s average at 30 fps
        last_motion_time_ = now();
      });
  imu_sub_ = create_subscription<sensor_msgs::msg::Imu>("imu", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {on_imu(m);});
  cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel_out", 10);
  hit_pub_ = create_publisher<HitEvent>("hit", 10);

  enable_srv_ = create_service<std_srvs::srv::SetBool>("~/enable",
      [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
      std::shared_ptr<std_srvs::srv::SetBool::Response> res) {
        enabled_ = req->data;
        res->success = true;
        res->message = enabled_ ? "motion enabled" : "SOFTWARE STOP: motion disabled";
        RCLCPP_WARN(get_logger(), "%s", res->message.c_str());
      });
  calib_srv_ = create_service<std_srvs::srv::Trigger>("~/calibrate_imu",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
        start_calibration();
        res->success = true;
        res->message = "calibrating IMU: keep the robot still";
      });

  start_calibration();
  timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate), [this]() {on_timer();});
  RCLCPP_INFO(get_logger(), "%s -> %s | hit > %.1f m/s^2 | services: %s/enable, %s/calibrate_imu",
    cmd_sub_->get_topic_name(), cmd_pub_->get_topic_name(), hit_threshold_, get_fully_qualified_name(),
    get_fully_qualified_name());
}

void SafetyMonitorNode::start_calibration()
{
  imu_ = std::make_unique<ImuMonitor>(up_axis_, fwd_axis_, right_axis_, hit_threshold_);
  calibrating_ = true;
  calib_start_ = now();
  RCLCPP_INFO(get_logger(), "IMU calibration: keep the robot still for %.1f s", calib_time_);
}

void SafetyMonitorNode::on_imu(const sensor_msgs::msg::Imu::ConstSharedPtr & msg)
{
  const ImuSample s{now().seconds(), msg->angular_velocity.x, msg->angular_velocity.y,
    msg->angular_velocity.z, msg->linear_acceleration.x, msg->linear_acceleration.y,
    msg->linear_acceleration.z};
  if (calibrating_) {
    if (!imu_->has_data()) {calib_start_ = now();}   // the calibration window starts at the FIRST sample
    imu_->add_calibration_sample(s);
    return;
  }
  const HitSide hit = imu_->update(s);
  if (hit == HitSide::kNone) {return;}
  // Plausibility: the robot's own starts/stops/turn changes also make acceleration spikes.
  //  - ignore everything shortly after the commanded motion changed
  //  - a FRONT hit is only possible while driving forward, a BACK hit only while reversing
  //    (otherwise "starting forward" would look exactly like "hit from behind")
  const double since_change = (now() - last_cmd_change_).seconds();
  const bool plausible = since_change > settle_time_ &&
    !(hit == HitSide::kFront && last_out_v_ <= 0.03) &&
    !(hit == HitSide::kBack && last_out_v_ >= -0.03);
  if (!plausible) {
    RCLCPP_DEBUG(get_logger(), "ignored spike %s %.1f m/s^2 (own motion)", to_string(hit), imu_->last_jump());
    return;
  }
  if (pending_hit_ == HitSide::kNone) {
    pending_hit_ = hit;
    pending_mag_ = imu_->last_jump();
  }
}

void SafetyMonitorNode::publish_hit(uint8_t side, double magnitude)
{
  HitEvent h;
  h.header.stamp = now();
  h.header.frame_id = "base_link";
  h.side = side;
  h.magnitude = static_cast<float>(magnitude);
  hit_pub_->publish(h);
}

void SafetyMonitorNode::on_timer()
{
  const rclcpp::Time t = now();
  geometry_msgs::msg::Twist out = cmd_in_;

  if (calibrating_ && imu_->has_data() && (t - calib_start_).seconds() >= calib_time_) {
    calibrating_ = false;
    if (imu_->finish_calibration()) {
      RCLCPP_INFO(get_logger(), "IMU calibrated: gyro bias %.4f rad/s", imu_->gyro_bias());
    } else {
      RCLCPP_WARN(get_logger(), "no IMU data: hit and stuck detection OFF");
    }
  }

  // hits -> HitEvent + short full stop
  if (pending_hit_ != HitSide::kNone) {
    const uint8_t side = pending_hit_ == HitSide::kFront ? HitEvent::FRONT :
      pending_hit_ == HitSide::kBack ? HitEvent::BACK :
      pending_hit_ == HitSide::kLeft ? HitEvent::LEFT : HitEvent::RIGHT;
    RCLCPP_WARN(get_logger(), "HIT on the %s (%.1f m/s^2) -> stop %.1f s", to_string(pending_hit_),
      pending_mag_, hit_hold_);
    publish_hit(side, pending_mag_);
    hit_until_ = t + rclcpp::Duration::from_seconds(hit_hold_);
    pending_hit_ = HitSide::kNone;
  }

  // stuck: a turn is commanded but the gyro sees (almost) no rotation
  const bool imu_ok = !calibrating_ && imu_->has_data() && t.seconds() - imu_->last_time() < 0.5;
  // judged on what was really SENT to the motors last cycle (not on the request: a disabled or
  // blocked robot is not "stuck")
  if (imu_ok && std::fabs(last_out_w_) > 0.6 && std::fabs(imu_->yaw_rate()) < stall_rate_) {
    if (!stalling_) {stall_since_ = t; stalling_ = true;}
    if ((t - stall_since_).seconds() > stall_time_) {
      RCLCPP_WARN(get_logger(), "STUCK: turn commanded (%.1f rad/s) but the gyro sees %.2f rad/s",
        last_out_w_, imu_->yaw_rate());
      publish_hit(HitEvent::STUCK, 0.0);   // report only: no hold, the behaviour backs off at once
      stalling_ = false;
    }
  } else {
    stalling_ = false;
  }

  // stuck while driving forward: commanded forward, but the camera image hardly changes
  // (pushing against something / wheels slipping). Steady pushing makes no IMU spike, so the
  // camera is the only sensor that notices.
  const bool motion_ok = (t - last_motion_time_).seconds() < 0.5;
  if (motion_ok && last_out_v_ > 0.05) {
    if (!driving_) {drive_since_ = t; driving_ = true; motion_avg_ = 5.0;}   // start optimistic
    if ((t - drive_since_).seconds() > forward_stuck_time_ && motion_avg_ < motion_min_) {
      RCLCPP_WARN(get_logger(), "STUCK: driving forward but the image does not change (motion %.2f < %.2f)",
        motion_avg_, motion_min_);
      publish_hit(HitEvent::STUCK, 0.0);   // report only: no hold, the behaviour backs off at once
      driving_ = false;
    }
  } else {
    driving_ = false;
  }

  // rules
  const char * why = nullptr;
  if (!enabled_) {why = "disabled";}
  else if (calibrating_) {why = "calibrating";}
  else if ((t - last_cmd_time_).seconds() > input_timeout_) {why = "no command";}
  else if (t < hit_until_) {why = "hit";}
  const bool idle = why && std::string(why) == "no command";
  if (idle) {
    // no behaviour active: send ONE stop, then stay silent so teleop can drive /cmd_vel
    if (!idle_stop_sent_) {
      cmd_pub_->publish(geometry_msgs::msg::Twist());
      idle_stop_sent_ = true;
      last_cmd_change_ = t;
    }
    last_out_v_ = 0.0;
    last_out_w_ = 0.0;
    return;
  }
  idle_stop_sent_ = false;
  if (why) {
    out = geometry_msgs::msg::Twist();
  } else if (obstacle_ && (t - last_obstacle_time_).seconds() < 0.5 && out.linear.x > 0.0) {
    out.linear.x = 0.0;   // obstacle ahead: no forward motion
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "obstacle ahead: forward motion blocked");
  }
  if (std::fabs(out.linear.x - last_out_v_) > 0.03 || std::fabs(out.angular.z - last_out_w_) > 0.3) {
    last_cmd_change_ = t;     // motion changed -> expect a jerk, ignore spikes for settle_time
  }
  last_out_v_ = out.linear.x;
  last_out_w_ = out.angular.z;
  cmd_pub_->publish(out);
}

}  // namespace rover_behaviors

RCLCPP_COMPONENTS_REGISTER_NODE(rover_behaviors::SafetyMonitorNode)
