#include "rover_behaviors/explore_room_server.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <rclcpp_components/register_node_macro.hpp>
#include "rover_behaviors/recovery_params.hpp"

namespace rover_behaviors
{

using rover_interfaces::msg::HitEvent;

ExploreRoomServer::ExploreRoomServer(const rclcpp::NodeOptions & options)
: Node("explore_room_server", options),
  goal_start_(0, 0, RCL_ROS_TIME), state_start_(0, 0, RCL_ROS_TIME), last_obstacle_time_(0, 0, RCL_ROS_TIME),
  clear_since_(0, 0, RCL_ROS_TIME), last_feedback_(0, 0, RCL_ROS_TIME),
  imu_(declare_parameter<std::string>("imu_up_axis", "+y"), "-z", "+x", 1e9)
{
  cruise_speed_ = declare_parameter<double>("cruise_speed", 0.12);       // m/s forward
  turn_speed_ = declare_parameter<double>("turn_speed", 1.5);            // rad/s while avoiding
  min_turn_ = declare_parameter<double>("min_turn_deg", 30.0) * M_PI / 180.0;  // turn at least this much
  clear_time_ = declare_parameter<double>("clear_time", 0.3);            // s corridor free before cruising
  stuck_pause_ = declare_parameter<double>("stuck_pause", 3.0);           // s rest before retrying
  const RecoveryParams rp = declare_recovery_params(*this, turn_speed_);
  booster_.set_params(rp.turn);
  recovery_.set_params(rp);
  const double rate = declare_parameter<double>("rate", 20.0);

  server_ = rclcpp_action::create_server<ExploreRoom>(this, "explore_room",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const ExploreRoom::Goal>) {
        if (goal_ && goal_->is_active()) {return rclcpp_action::GoalResponse::REJECT;}
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](const std::shared_ptr<GoalHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
      [this](const std::shared_ptr<GoalHandle> h) {on_accepted(h);});
  obstacle_sub_ = create_subscription<std_msgs::msg::Bool>("obstacle_ahead", 10,
      [this](std_msgs::msg::Bool::ConstSharedPtr m) {obstacle_ = m->data; last_obstacle_time_ = now();});
  left_sub_ = create_subscription<std_msgs::msg::Float32>("blocked_left", 10,
      [this](std_msgs::msg::Float32::ConstSharedPtr m) {blocked_left_ = m->data;});
  right_sub_ = create_subscription<std_msgs::msg::Float32>("blocked_right", 10,
      [this](std_msgs::msg::Float32::ConstSharedPtr m) {blocked_right_ = m->data;});
  imu_sub_ = create_subscription<sensor_msgs::msg::Imu>("imu", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {
        imu_.update({now().seconds(), m->angular_velocity.x, m->angular_velocity.y, m->angular_velocity.z,
          m->linear_acceleration.x, m->linear_acceleration.y, m->linear_acceleration.z});
      });
  hit_sub_ = create_subscription<HitEvent>("hit", 10,
      [this](HitEvent::ConstSharedPtr m) {hit_side_ = m->side; pending_hit_ = true;});
  cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
  timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate), [this]() {on_timer();});
  RCLCPP_INFO(get_logger(), "action server ready: %s/explore_room", get_namespace());
}

const char * ExploreRoomServer::name(State s)
{
  switch (s) {
    case State::kCruise: return "CRUISE";
    case State::kAvoid: return "AVOID";
    case State::kRecover: return "RECOVER";
    default: return "STUCK";
  }
}

void ExploreRoomServer::on_accepted(const std::shared_ptr<GoalHandle> handle)
{
  goal_ = handle;
  duration_ = handle->get_goal()->duration;
  goal_start_ = now();
  turns_ = 0;
  hits_ = 0;
  pending_hit_ = false;
  state_ = State::kAvoid;
  set_state(State::kCruise, "new goal");
  RCLCPP_INFO(get_logger(), "GOAL: explore for %s", duration_ > 0 ?
    (std::to_string(static_cast<int>(duration_)) + " s").c_str() : "ever (until cancelled)");
}

void ExploreRoomServer::set_state(State s, const char * why)
{
  if (s == state_) {return;}
  RCLCPP_INFO(get_logger(), "%s -> %s (%s)", name(state_), name(s), why);
  state_ = s;
  state_start_ = now();
  imu_.reset_turned();
  booster_.reset(now().seconds());
  clear_tracking_ = false;
}

void ExploreRoomServer::start_recovery(const rclcpp::Time & t, uint8_t side, const char * why)
{
  // first turn: away from a side hit, else toward the freer side of the corridor
  double dir = (blocked_left_ <= blocked_right_) ? 1.0 : -1.0;
  if (side == HitEvent::LEFT) {dir = -1.0;}
  if (side == HitEvent::RIGHT) {dir = 1.0;}
  recovery_.start(t.seconds(), side == HitEvent::BACK, dir);
  state_ = State::kCruise;            // make set_state log the change even from RECOVER/STUCK
  set_state(State::kRecover, why);
}

void ExploreRoomServer::finish(bool canceled)
{
  cmd_pub_->publish(geometry_msgs::msg::Twist());
  auto r = std::make_shared<ExploreRoom::Result>();
  r->explored_time = static_cast<float>((now() - goal_start_).seconds());
  r->obstacle_turns = turns_;
  r->hits = hits_;
  if (canceled) {goal_->canceled(r);} else {goal_->succeed(r);}
  RCLCPP_INFO(get_logger(), "RESULT: explored %.0f s, %u obstacle turns, %u hits%s", r->explored_time,
    turns_, hits_, canceled ? " (cancelled)" : "");
  goal_.reset();
}

void ExploreRoomServer::on_timer()
{
  if (!goal_ || !goal_->is_active()) {return;}
  const rclcpp::Time t = now();
  if (goal_->is_canceling()) {finish(true); return;}
  if (duration_ > 0.0 && (t - goal_start_).seconds() >= duration_) {finish(false); return;}

  const bool blocked = obstacle_ && (t - last_obstacle_time_).seconds() < 0.5;
  const bool imu_ok = imu_.has_data() && t.seconds() - imu_.last_time() < 0.5;
  const double in_state = (t - state_start_).seconds();
  const double turned = std::fabs(imu_.turned());
  geometry_msgs::msg::Twist cmd;

  // ---- transitions ----
  const double ts = t.seconds();
  if (pending_hit_) {
    pending_hit_ = false;
    if (state_ == State::kRecover) {
      // the maneuver handles "not turning" itself; only a hit from behind changes the plan
      if (hit_side_ == HitEvent::BACK) {recovery_.obstacle_behind(ts);}
    } else if (state_ != State::kStuck) {
      ++hits_;
      start_recovery(t, hit_side_, hit_side_ == HitEvent::STUCK ? "stuck reported by safety_monitor" :
        "hit reported by safety_monitor");
    }
  } else if (state_ == State::kCruise && blocked) {
    turn_dir_ = (blocked_left_ <= blocked_right_) ? 1.0 : -1.0;   // turn toward the freer side
    ++turns_;
    set_state(State::kAvoid, turn_dir_ > 0 ? "obstacle ahead, left is freer" : "obstacle ahead, right is freer");
  } else if (state_ == State::kAvoid) {
    const bool turned_enough = imu_ok ? turned >= min_turn_ : in_state >= min_turn_ / turn_speed_;
    if (!blocked) {
      if (!clear_tracking_) {clear_since_ = t; clear_tracking_ = true;}
    } else {
      clear_tracking_ = false;
    }
    if (turned_enough && clear_tracking_ && (t - clear_since_).seconds() >= clear_time_) {
      set_state(State::kCruise, "corridor free");
    } else if (imu_ok && booster_.exhausted(ts)) {
      ++hits_;
      start_recovery(t, HitEvent::STUCK, "cannot turn away even at full power");
    }
  } else if (state_ == State::kRecover) {
    if (recovery_.done()) {
      set_state(State::kCruise, "free again");
    } else if (recovery_.failed()) {
      RCLCPP_WARN(get_logger(), "STUCK: backed off and tried both sides %d times - please help me; "
        "trying again in %.0f s", recovery_.attempt(), stuck_pause_);
      set_state(State::kStuck, "could not free itself");
    }
  } else if (state_ == State::kStuck && in_state >= stuck_pause_) {
    start_recovery(t, HitEvent::STUCK, "rested, trying to free itself again");
  }

  // ---- commands ----
  switch (state_) {
    case State::kCruise: cmd.linear.x = cruise_speed_; break;
    case State::kAvoid: cmd.angular.z = booster_.command(ts, turn_dir_, imu_.yaw_rate()); break;
    case State::kRecover: {
        const auto c = recovery_.update(ts, imu_.turned(), imu_.yaw_rate());
        cmd.linear.x = c.linear;
        cmd.angular.z = c.angular;
        break;
      }
    case State::kStuck: break;                 // rest (motors off), then try again
  }
  cmd_pub_->publish(cmd);

  if ((t - last_feedback_).seconds() >= 0.5) {
    auto fb = std::make_shared<ExploreRoom::Feedback>();
    fb->state = name(state_);
    fb->elapsed = static_cast<float>((t - goal_start_).seconds());
    fb->obstacle_turns = turns_;
    fb->hits = hits_;
    goal_->publish_feedback(fb);
    last_feedback_ = t;
  }
}

}  // namespace rover_behaviors

RCLCPP_COMPONENTS_REGISTER_NODE(rover_behaviors::ExploreRoomServer)
