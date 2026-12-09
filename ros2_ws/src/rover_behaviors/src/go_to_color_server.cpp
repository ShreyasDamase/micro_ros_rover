#include "rover_behaviors/go_to_color_server.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <set>
#include <rclcpp_components/register_node_macro.hpp>
#include "rover_behaviors/recovery_params.hpp"

namespace rover_behaviors
{

using rover_interfaces::msg::HitEvent;

namespace
{
double wrap(double a)   // -> (-pi, pi]
{
  while (a > M_PI) {a -= 2.0 * M_PI;}
  while (a <= -M_PI) {a += 2.0 * M_PI;}
  return a;
}
double deg(double rad) {return rad * 180.0 / M_PI;}
}  // namespace

GoToColorServer::GoToColorServer(const rclcpp::NodeOptions & options)
: Node("go_to_color_server", options),
  state_start_(0, 0, RCL_ROS_TIME), phase_start_(0, 0, RCL_ROS_TIME), last_seen_(0, 0, RCL_ROS_TIME),
  last_feedback_(0, 0, RCL_ROS_TIME), last_obstacle_time_(0, 0, RCL_ROS_TIME),
  imu_(declare_parameter<std::string>("imu_up_axis", "+y"), "-z", "+x", 1e9)   // gyro only, no hit check
{
  kp_angular_ = declare_parameter<double>("kp_angular", 1.5);               // (rad/s) per rad of bearing
  max_angular_ = declare_parameter<double>("max_angular", 2.0);             // rad/s
  bearing_deadband_ = declare_parameter<double>("bearing_deadband", 0.05);  // rad (~3 deg)
  kp_linear_ = declare_parameter<double>("kp_linear", 0.8);                 // (m/s) per m of distance error
  max_linear_ = declare_parameter<double>("max_linear", 0.15);              // m/s
  default_stop_distance_ = declare_parameter<double>("stop_distance", 0.30);  // m
  distance_tolerance_ = declare_parameter<double>("distance_tolerance", 0.04);  // m
  lost_timeout_ = declare_parameter<double>("lost_timeout", 0.7);           // s
  scan_angular_ = declare_parameter<double>("scan_angular", 2.5);           // rad/s base turn rate
  scan_step_ = declare_parameter<double>("scan_step_deg", 45.0) * M_PI / 180.0;  // 8 stops = 360 deg
  look_time_ = declare_parameter<double>("look_time", 0.6);                 // s standing still per stop
  turn_tolerance_ = declare_parameter<double>("turn_tolerance_deg", 10.0) * M_PI / 180.0;
  search_speed_ = declare_parameter<double>("search_speed", 0.12);          // m/s driving to a new spot
  search_time_ = declare_parameter<double>("search_time", 3.0);             // s per search drive (grows)
  stuck_pause_ = declare_parameter<double>("stuck_pause", 3.0);             // s rest before retrying
  confirm_frames_ = static_cast<int>(declare_parameter<int>("confirm_frames", 3));   // seen N frames in a row
  reached_frames_ = static_cast<int>(declare_parameter<int>("reached_frames", 5));   // close N frames in a row
  max_jump_ = declare_parameter<double>("max_jump", 0.4);   // > 40% distance change while following = other object
  const RecoveryParams rp = declare_recovery_params(*this, scan_angular_);
  booster_.set_params(rp.turn);
  recovery_.set_params(rp);
  const double rate = declare_parameter<double>("rate", 20.0);              // Hz

  server_ = rclcpp_action::create_server<GoToColor>(this, "go_to_color",
      [this](const rclcpp_action::GoalUUID & id, std::shared_ptr<const GoToColor::Goal> g) {
        return on_goal(id, g);
      },
      [](const std::shared_ptr<GoalHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
      [this](const std::shared_ptr<GoalHandle> h) {on_accepted(h);});
  det_sub_ = create_subscription<rover_interfaces::msg::ColorDetectionArray>("detections", 10,
      [this](rover_interfaces::msg::ColorDetectionArray::ConstSharedPtr m) {on_detections(m);});
  imu_sub_ = create_subscription<sensor_msgs::msg::Imu>("imu", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {
        imu_.update({now().seconds(), m->angular_velocity.x, m->angular_velocity.y, m->angular_velocity.z,
          m->linear_acceleration.x, m->linear_acceleration.y, m->linear_acceleration.z});
      });
  hit_sub_ = create_subscription<HitEvent>("hit", 10,
      [this](HitEvent::ConstSharedPtr m) {
        if (goal_) {hit_side_ = m->side; pending_hit_ = true;}
      });
  obstacle_sub_ = create_subscription<std_msgs::msg::Bool>("obstacle_ahead", 10,
      [this](std_msgs::msg::Bool::ConstSharedPtr m) {obstacle_ = m->data; last_obstacle_time_ = now();});
  left_sub_ = create_subscription<std_msgs::msg::Float32>("blocked_left", 10,
      [this](std_msgs::msg::Float32::ConstSharedPtr m) {blocked_left_ = m->data;});
  right_sub_ = create_subscription<std_msgs::msg::Float32>("blocked_right", 10,
      [this](std_msgs::msg::Float32::ConstSharedPtr m) {blocked_right_ = m->data;});
  cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
  timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate), [this]() {on_timer();});
  RCLCPP_INFO(get_logger(), "action server ready: %s/go_to_color (turns %.1f..%.1f rad/s, %.0f deg steps)",
    get_namespace(), scan_angular_, rp.turn.max_rate, deg(scan_step_));
}

const char * GoToColorServer::name(State s)
{
  switch (s) {
    case State::kScan: return "SCAN";
    case State::kTurnTo: return "TURN_TO";
    case State::kFollow: return "FOLLOW";
    case State::kSearch: return "SEARCH";
    case State::kRecover: return "RECOVER";
    default: return "STUCK";
  }
}

rclcpp_action::GoalResponse GoToColorServer::on_goal(const rclcpp_action::GoalUUID &,
  std::shared_ptr<const GoToColor::Goal> goal)
{
  static const std::set<std::string> colors{"red", "orange", "yellow", "green", "blue"};
  if (!colors.count(goal->color)) {
    RCLCPP_WARN(get_logger(), "rejected: unknown colour '%s'", goal->color.c_str());
    return rclcpp_action::GoalResponse::REJECT;
  }
  if (goal_ && goal_->is_active()) {
    RCLCPP_WARN(get_logger(), "rejected: a goal is already running (cancel it first)");
    return rclcpp_action::GoalResponse::REJECT;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

void GoToColorServer::on_accepted(const std::shared_ptr<GoalHandle> handle)
{
  goal_ = handle;
  color_ = handle->get_goal()->color;
  stop_distance_ = handle->get_goal()->stop_distance > 0.0 ?
    handle->get_goal()->stop_distance : default_stop_distance_;
  imu_.reset_turned();                 // heading 0 = where the robot faces now
  marked_ = false;
  mark_distance_ = 1e9;
  pending_hit_ = false;
  scans_done_ = 0;
  seen_count_ = close_count_ = 0;
  jumping_ = false;
  last_seen_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
  state_ = State::kFollow;             // force the transition log
  set_state(State::kScan, "new goal: look around first");
  RCLCPP_INFO(get_logger(), "GOAL: go to '%s', stop at %.2f m (searching until found or cancelled)",
    color_.c_str(), stop_distance_);
}

void GoToColorServer::set_state(State s, const std::string & why)
{
  if (s == state_) {return;}
  RCLCPP_INFO(get_logger(), "%s -> %s (%s)", name(state_), name(s), why.c_str());
  state_ = s;
  state_start_ = now();
  phase_start_ = now();
  booster_.reset(now().seconds());     // every new turn starts at base power
  avoiding_ = false;
  if (s == State::kScan) {
    scan_turning_ = false;             // a scan starts by LOOKING at the current direction
    scan_stops_ = 0;
    step_start_heading_ = heading();
  }
}

void GoToColorServer::start_recovery(const rclcpp::Time & t, uint8_t side, const std::string & why)
{
  // preferred first turn: toward the mark if we have one, else away from a side hit, else left
  double dir = marked_ ? (wrap(mark_heading_ - heading()) >= 0.0 ? 1.0 : -1.0) : 1.0;
  if (side == HitEvent::LEFT) {dir = -1.0;}
  if (side == HitEvent::RIGHT) {dir = 1.0;}
  recovery_.start(t.seconds(), side == HitEvent::BACK, dir);
  state_ = State::kScan;               // make set_state log the change even from RECOVER/STUCK
  set_state(State::kRecover, why);
}

void GoToColorServer::on_detections(const rover_interfaces::msg::ColorDetectionArray::ConstSharedPtr & msg)
{
  if (!goal_) {return;}
  const rover_interfaces::msg::ColorDetection * found = nullptr;
  for (const auto & d : msg->detections) {
    if (d.color == color_) {found = &d;}
  }
  if (!found) {seen_count_ = 0; close_count_ = 0; return;}
  const double z = found->position.z;
  // while following, a big distance jump means a different object took over the view: ignore it
  // (unless it persists for 1 s - then the old reading was the wrong one)
  if (state_ == State::kFollow && seen_count_ > 0 &&
    std::fabs(z - target_z_) > std::max(0.15, max_jump_ * target_z_))
  {
    if (!jumping_) {jumping_ = true; jump_since_ = now();}
    if ((now() - jump_since_).seconds() < 1.0) {return;}
  }
  jumping_ = false;
  ++seen_count_;
  close_count_ = (z <= stop_distance_ + distance_tolerance_) ? close_count_ + 1 : 0;
  target_x_ = found->position.x;
  target_z_ = z;
  if (seen_count_ < confirm_frames_) {return;}        // not confirmed yet: no mark, not "fresh"
  last_seen_ = now();
  // mark it as an IMU heading: robot heading + camera bearing (bearing > 0 = right = minus heading)
  const double abs_heading = heading() - std::atan2(target_x_, target_z_);
  // during the scan keep the CLOSEST confirmed sighting; while driving the mark follows the target
  if (state_ != State::kScan || target_z_ < mark_distance_) {
    if (!marked_ || state_ == State::kScan) {
      RCLCPP_INFO(get_logger(), "mark %s: heading %+.0f deg, %.2f m", color_.c_str(), deg(wrap(abs_heading)),
        target_z_);
    }
    mark_heading_ = abs_heading;
    mark_distance_ = target_z_;
    marked_ = true;
  }
}

void GoToColorServer::finish_reached(const std::string & message)
{
  cmd_pub_->publish(geometry_msgs::msg::Twist());     // stop
  auto result = std::make_shared<GoToColor::Result>();
  result->reached = true;
  result->final_distance = static_cast<float>(target_z_);
  result->message = message;
  goal_->succeed(result);
  RCLCPP_INFO(get_logger(), "RESULT: reached (%s)", message.c_str());
  goal_.reset();
}

void GoToColorServer::on_timer()
{
  if (!goal_ || !goal_->is_active()) {return;}        // no goal: publish nothing (others may drive)
  const rclcpp::Time t = now();
  const double ts = t.seconds();
  if (goal_->is_canceling()) {
    cmd_pub_->publish(geometry_msgs::msg::Twist());
    auto result = std::make_shared<GoToColor::Result>();
    result->message = "cancelled";
    goal_->canceled(result);
    RCLCPP_INFO(get_logger(), "goal cancelled");
    goal_.reset();
    return;
  }

  const bool fresh = (t - last_seen_).seconds() < lost_timeout_;
  const bool imu_ok = imu_.has_data() && ts - imu_.last_time() < 0.5;
  const bool blocked = obstacle_ && (t - last_obstacle_time_).seconds() < 0.5;
  const double yaw_rate = imu_.yaw_rate();
  const double phase = (t - phase_start_).seconds();
  const double in_state = (t - state_start_).seconds();
  const double to_mark = wrap(mark_heading_ - heading());   // + = mark is to the left
  geometry_msgs::msg::Twist cmd;

  // ---------------- transitions ----------------
  if (pending_hit_) {
    pending_hit_ = false;
    if (state_ == State::kRecover) {
      // the maneuver handles "not turning" itself; only a hit from behind changes the plan
      if (hit_side_ == HitEvent::BACK) {recovery_.obstacle_behind(ts);}
    } else if (state_ != State::kStuck) {
      start_recovery(t, hit_side_, hit_side_ == HitEvent::STUCK ? "stuck reported by safety_monitor" :
        "hit reported by safety_monitor");
    }
  }

  if (state_ == State::kRecover) {
    if (recovery_.done()) {
      if (marked_) {set_state(State::kTurnTo, "free again, turning back to the mark");} else {
        set_state(State::kScan, "free again, looking around");
      }
    } else if (recovery_.failed()) {
      RCLCPP_WARN(get_logger(), "STUCK: backed off and tried both sides %d times - please help me; "
        "trying again in %.0f s", recovery_.attempt(), stuck_pause_);
      set_state(State::kStuck, "could not free itself");
    }
  } else if (state_ == State::kStuck) {
    if (in_state >= stuck_pause_) {start_recovery(t, HitEvent::STUCK, "rested, trying to free itself again");}
  } else if (state_ == State::kScan) {
    if (!scan_turning_ && phase >= look_time_) {          // finished looking at this stop
      if (scan_stops_ >= 8) {                             // 8 x 45 deg looked at = full circle
        if (marked_) {
          set_state(State::kTurnTo, "360 deg scan done, " + color_ + " marked at " +
            std::to_string(static_cast<int>(deg(wrap(mark_heading_)))) + " deg");
        } else {
          ++scans_done_;
          set_state(State::kSearch, color_ + " not seen in 360 deg (scan " + std::to_string(scans_done_) +
            "), driving to a new spot");
        }
      } else {
        scan_turning_ = true;
        step_start_heading_ = heading();
        phase_start_ = t;
        booster_.reset(ts);
      }
    } else if (scan_turning_) {
      // a step counts only when the gyro saw the rotation (no IMU -> time based fallback)
      const double step_time = scan_step_ / std::max(0.05, std::fabs(scan_angular_));
      const bool done = imu_ok ? std::fabs(heading() - step_start_heading_) >= scan_step_ : phase >= step_time;
      if (done) {
        scan_turning_ = false;
        ++scan_stops_;
        phase_start_ = t;
      } else if (imu_ok && booster_.exhausted(ts)) {
        start_recovery(t, HitEvent::STUCK, "cannot turn even at full power (wedged?)");
      }
    }
  } else if (state_ == State::kTurnTo) {
    if (fresh && std::fabs(std::atan2(target_x_, target_z_)) < 0.35) {
      set_state(State::kFollow, "target in view");
    } else if (std::fabs(to_mark) < turn_tolerance_ && in_state > 0.3) {
      if (fresh) {set_state(State::kFollow, "facing the mark");} else if (in_state > 2.5) {
        marked_ = false;
        mark_distance_ = 1e9;
        set_state(State::kScan, "facing the mark but nothing there, looking around again");
      }
    } else if (imu_ok && booster_.exhausted(ts)) {
      start_recovery(t, HitEvent::STUCK, "cannot turn to the mark even at full power");
    } else if (in_state > 10.0) {
      set_state(State::kScan, "could not turn to the mark");
    }
  } else if (state_ == State::kFollow) {
    if (fresh && close_count_ >= reached_frames_) {
      finish_reached("reached " + color_ + " at " + std::to_string(target_z_).substr(0, 4) + " m");
      return;
    }
    if (!fresh) {
      // the cube can drop out of the bottom of the image in the last centimetres
      if (target_z_ <= stop_distance_ + 0.15 && in_state > 1.0) {
        finish_reached("reached " + color_ + " (left the image while close)");
        return;
      }
      set_state(State::kTurnTo, "lost from view, turning to the IMU mark");
    }
  } else if (state_ == State::kSearch) {
    const double drive_time = search_time_ * (1.0 + 0.5 * std::min(scans_done_, 4));   // further each time
    if (fresh) {
      set_state(State::kFollow, color_ + " spotted while searching");
    } else if (blocked && !avoiding_) {
      avoiding_ = true;                                   // turn toward the freer side until clear
      avoid_dir_ = (blocked_left_ <= blocked_right_) ? 1.0 : -1.0;
      booster_.reset(ts);
    } else if (avoiding_ && !blocked) {
      avoiding_ = false;
    } else if (avoiding_ && imu_ok && booster_.exhausted(ts)) {
      start_recovery(t, HitEvent::STUCK, "cannot turn away from the obstacle");
    } else if (in_state >= drive_time) {
      set_state(State::kScan, "new spot reached, looking around");
    }
  }

  // ---------------- commands ----------------
  switch (state_) {
    case State::kScan:
      if (scan_turning_) {cmd.angular.z = booster_.command(ts, 1.0, yaw_rate);}
      break;
    case State::kTurnTo:
      if (std::fabs(to_mark) >= turn_tolerance_) {
        cmd.angular.z = booster_.command(ts, to_mark > 0 ? 1.0 : -1.0, yaw_rate);
      }
      break;
    case State::kFollow: {
        double bearing = std::atan2(target_x_, target_z_);
        if (std::fabs(bearing) < bearing_deadband_) {bearing = 0.0;}
        // bearing > 0 = target to the right -> turn right = negative angular.z (REP-103: +z left)
        cmd.angular.z = std::clamp(-kp_angular_ * bearing, -max_angular_, max_angular_);
        const double v = std::clamp(kp_linear_ * (target_z_ - stop_distance_), 0.0, max_linear_);
        cmd.linear.x = v * std::max(0.0, std::cos(bearing));   // slower while far off-centre
        break;
      }
    case State::kSearch:
      if (avoiding_) {cmd.angular.z = booster_.command(ts, avoid_dir_, yaw_rate);} else {
        cmd.linear.x = search_speed_;
      }
      break;
    case State::kRecover: {
        const auto c = recovery_.update(ts, heading(), yaw_rate);
        cmd.linear.x = c.linear;
        cmd.angular.z = c.angular;
        break;
      }
    case State::kStuck:
      break;                                              // rest (motors off), then try again
  }
  cmd_pub_->publish(cmd);

  if ((t - last_feedback_).seconds() >= 0.2) {             // feedback at 5 Hz
    auto fb = std::make_shared<GoToColor::Feedback>();
    fb->state = name(state_);
    fb->distance = fresh ? static_cast<float>(target_z_) : 0.0f;
    fb->bearing_deg = fresh ? static_cast<float>(deg(std::atan2(target_x_, target_z_))) : 0.0f;
    goal_->publish_feedback(fb);
    last_feedback_ = t;
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
      "%s | heading %+.0f deg | stop %d/8 | turn power %.1f rad/s | %s | %s",
      name(state_), deg(wrap(heading())), scan_stops_, booster_.rate(),
      state_ == State::kRecover ? recovery_.describe() : "-",
      fresh ? (color_ + " " + std::to_string(target_z_).substr(0, 4) + " m").c_str() : "not in view");
  }
}

}  // namespace rover_behaviors

RCLCPP_COMPONENTS_REGISTER_NODE(rover_behaviors::GoToColorServer)
