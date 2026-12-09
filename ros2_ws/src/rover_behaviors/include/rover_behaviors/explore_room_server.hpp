// ExploreRoomServer — action server "explore_room" (rover_interfaces/action/ExploreRoom).
// Wander around the room without hitting things, for `duration` s (0 = until cancelled).
//   sub  obstacle_ahead              std_msgs/Bool    from obstacle_detector
//   sub  blocked_left/blocked_right  std_msgs/Float32 which side of the corridor is freer
//   sub  imu                         sensor_msgs/Imu  gyro -> measured turn angles
//   sub  hit                         rover_interfaces/HitEvent from safety_monitor
//   pub  cmd_vel                     geometry_msgs/Twist (only while a goal is active) -> safety_monitor
// States: CRUISE (drive forward) -> AVOID (obstacle: turn toward the freer side until the corridor is
//         free, at least min_turn; TurnBooster adds power if the gyro sees no rotation) -> CRUISE.
//         RECOVER (hit/stuck: blind back-off, then gyro-checked turn, other side if blocked, repeat
//         stronger) -> CRUISE.  STUCK (recovery failed: rest stuck_pause s, ask for help, try again).
#pragma once

#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <rover_interfaces/action/explore_room.hpp>
#include <rover_interfaces/msg/hit_event.hpp>
#include "rover_behaviors/imu_monitor.hpp"
#include "rover_behaviors/recovery_maneuver.hpp"

namespace rover_behaviors
{

class ExploreRoomServer : public rclcpp::Node
{
public:
  using ExploreRoom = rover_interfaces::action::ExploreRoom;
  using GoalHandle = rclcpp_action::ServerGoalHandle<ExploreRoom>;

  explicit ExploreRoomServer(const rclcpp::NodeOptions & options);

private:
  enum class State {kCruise, kAvoid, kRecover, kStuck};

  void on_accepted(const std::shared_ptr<GoalHandle> handle);
  void on_timer();
  void set_state(State s, const char * why);
  void finish(bool canceled);
  void start_recovery(const rclcpp::Time & t, uint8_t side, const char * why);
  static const char * name(State s);

  double cruise_speed_, turn_speed_, min_turn_, clear_time_, stuck_pause_;

  std::shared_ptr<GoalHandle> goal_;
  double duration_ = 0.0;
  rclcpp::Time goal_start_, state_start_, last_obstacle_time_, clear_since_, last_feedback_;
  State state_ = State::kCruise;
  bool obstacle_ = false, clear_tracking_ = false, pending_hit_ = false;
  float blocked_left_ = 0.0f, blocked_right_ = 0.0f;
  double turn_dir_ = 1.0;     // +1 left, -1 right
  uint8_t hit_side_ = 0;
  uint32_t turns_ = 0, hits_ = 0;
  TurnBooster booster_;
  RecoveryManeuver recovery_;
  ImuMonitor imu_;

  rclcpp_action::Server<ExploreRoom>::SharedPtr server_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr obstacle_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr left_sub_, right_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<rover_interfaces::msg::HitEvent>::SharedPtr hit_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace rover_behaviors
