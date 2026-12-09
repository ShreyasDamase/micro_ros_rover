// GoToColorServer — action server "go_to_color" (rover_interfaces/action/GoToColor).
// Goal: colour (+ optional stop distance). Feedback: state, distance, bearing. Result: reached.
// The robot NEVER gives up on its own: it keeps searching until it reaches the colour or the goal is
// cancelled (teleop key / ros2 action cancel). It only ends with "reached".
//   sub  detections                 rover_interfaces/ColorDetectionArray (metres, camera optical frame)
//   sub  imu                        sensor_msgs/Imu   gyro -> robot heading (target "marked" as a heading)
//   sub  hit                        rover_interfaces/HitEvent from safety_monitor -> RECOVER
//   sub  obstacle_ahead, blocked_left/right   from obstacle_detector (SEARCH: drive around obstacles)
//   pub  cmd_vel                    geometry_msgs/Twist (only while a goal is active) -> safety_monitor
// States:
//   SCAN     look around: 8 stops x 45 deg = 360 deg, each step really measured by the gyro. Turns use
//            the TurnBooster: no rotation -> more power. Every sighting is marked as an IMU heading.
//   TURN_TO  turn (gyro) to the marked heading
//   FOLLOW   steer on the camera bearing, drive until stop_distance -> succeed. Tracking: a sudden
//            distance jump = a different object came into view -> ignored; "reached" needs
//            reached_frames consecutive close readings (one bad frame can not end the goal).
//   SEARCH   nothing seen in a full circle -> drive to a new spot (avoiding obstacles), then SCAN again
//   RECOVER  hit / stuck: blind back-off, then turn (gyro-checked, other side if blocked), repeat
//            stronger; if it still cannot free itself it pauses (STUCK, asks for help) and tries again.
#pragma once

#include <memory>
#include <string>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <rover_interfaces/action/go_to_color.hpp>
#include <rover_interfaces/msg/color_detection_array.hpp>
#include <rover_interfaces/msg/hit_event.hpp>
#include "rover_behaviors/imu_monitor.hpp"
#include "rover_behaviors/recovery_maneuver.hpp"

namespace rover_behaviors
{

class GoToColorServer : public rclcpp::Node
{
public:
  using GoToColor = rover_interfaces::action::GoToColor;
  using GoalHandle = rclcpp_action::ServerGoalHandle<GoToColor>;

  explicit GoToColorServer(const rclcpp::NodeOptions & options);

private:
  enum class State {kScan, kTurnTo, kFollow, kSearch, kRecover, kStuck};

  rclcpp_action::GoalResponse on_goal(const rclcpp_action::GoalUUID &,
    std::shared_ptr<const GoToColor::Goal> goal);
  void on_accepted(const std::shared_ptr<GoalHandle> handle);
  void on_detections(const rover_interfaces::msg::ColorDetectionArray::ConstSharedPtr & msg);
  void on_timer();
  void set_state(State s, const std::string & why);
  void start_recovery(const rclcpp::Time & t, uint8_t side, const std::string & why);
  void finish_reached(const std::string & message);
  static const char * name(State s);
  double heading() const {return imu_.turned();}   // rad, + = left, since the goal started

  // parameters
  double kp_angular_, max_angular_, bearing_deadband_, kp_linear_, max_linear_;
  double default_stop_distance_, distance_tolerance_, lost_timeout_;
  double scan_angular_, scan_step_, look_time_, turn_tolerance_;
  double search_speed_, search_time_, stuck_pause_;
  int confirm_frames_, reached_frames_;
  double max_jump_;

  // goal
  std::shared_ptr<GoalHandle> goal_;
  std::string color_;
  double stop_distance_ = 0.3;

  // state
  State state_ = State::kScan;
  rclcpp::Time state_start_, phase_start_, last_seen_, last_feedback_, last_obstacle_time_;
  double target_x_ = 0.0, target_z_ = 0.0;
  // tracking (reject other objects, confirm sightings)
  int seen_count_ = 0, close_count_ = 0;
  bool jumping_ = false;
  rclcpp::Time jump_since_{0, 0, RCL_ROS_TIME};
  // the mark: where the target is, as an IMU heading
  bool marked_ = false;
  double mark_heading_ = 0.0, mark_distance_ = 1e9;
  // scan
  bool scan_turning_ = false;
  int scan_stops_ = 0, scans_done_ = 0;
  double step_start_heading_ = 0.0;
  // search
  bool obstacle_ = false, avoiding_ = false;
  float blocked_left_ = 0.0f, blocked_right_ = 0.0f;
  double avoid_dir_ = 1.0;
  // hits / recovery
  uint8_t hit_side_ = 0;
  bool pending_hit_ = false;
  TurnBooster booster_;
  RecoveryManeuver recovery_;
  ImuMonitor imu_;

  rclcpp_action::Server<GoToColor>::SharedPtr server_;
  rclcpp::Subscription<rover_interfaces::msg::ColorDetectionArray>::SharedPtr det_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<rover_interfaces::msg::HitEvent>::SharedPtr hit_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr obstacle_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr left_sub_, right_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace rover_behaviors
