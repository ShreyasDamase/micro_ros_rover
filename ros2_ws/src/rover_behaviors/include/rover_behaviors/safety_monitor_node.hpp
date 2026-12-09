// SafetyMonitorNode — the single safety layer between ALL behaviours and the motors
// (same idea as Nav2's collision_monitor).
//   sub  cmd_vel_in      geometry_msgs/Twist  requested velocity from the active behaviour
//   sub  obstacle_ahead  std_msgs/Bool        from obstacle_detector
//   sub  imu             sensor_msgs/Imu      gyro + accelerometer of the phone
//   pub  cmd_vel_out     geometry_msgs/Twist  filtered velocity -> /cmd_vel -> micro-ROS -> ESP32
//   pub  hit             rover_interfaces/HitEvent  collision (side from the accel spike) or STUCK
//   srv  ~/enable        std_srvs/SetBool     false = software stop (always zero), true = resume
//   srv  ~/calibrate_imu std_srvs/Trigger     re-measure gyro bias + accel baseline (robot must be still)
// Rules (in this order):
//   1. disabled or IMU calibrating          -> zero
//   2. no cmd_vel_in for input_timeout s    -> zero (a crashed/finished behaviour cannot keep driving)
//   3. hit detected                         -> zero for hit_hold s, publish HitEvent
//   4. obstacle ahead                       -> forward speed clipped to 0 (turning and reversing allowed)
//   5. turn commanded but gyro sees none for stall_time s -> HitEvent STUCK
//   6. forward commanded but the camera image does not change (sub image_motion) for
//      forward_stuck_time s -> HitEvent STUCK (pushing against something; no IMU spike)
#pragma once

#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <rover_interfaces/msg/hit_event.hpp>
#include "rover_behaviors/imu_monitor.hpp"

namespace rover_behaviors
{

class SafetyMonitorNode : public rclcpp::Node
{
public:
  explicit SafetyMonitorNode(const rclcpp::NodeOptions & options);

private:
  void on_imu(const sensor_msgs::msg::Imu::ConstSharedPtr & msg);
  void on_timer();
  void publish_hit(uint8_t side, double magnitude);
  void start_calibration();

  double input_timeout_, hit_hold_, calib_time_, stall_time_, stall_rate_;
  std::string up_axis_, fwd_axis_, right_axis_;
  double hit_threshold_;
  bool enabled_ = true;

  std::unique_ptr<ImuMonitor> imu_;
  bool calibrating_ = true;
  rclcpp::Time calib_start_, last_cmd_time_, last_obstacle_time_, hit_until_, stall_since_;
  geometry_msgs::msg::Twist cmd_in_;
  bool obstacle_ = false, stalling_ = false, idle_stop_sent_ = false;
  HitSide pending_hit_ = HitSide::kNone;
  double pending_mag_ = 0.0;
  double last_out_w_ = 0.0;   // angular.z actually sent last cycle (for the stuck check)
  double last_out_v_ = 0.0;   // linear.x actually sent last cycle (which hit sides are possible)
  double settle_time_ = 0.5;  // s after a motion change in which spikes are ignored
  rclcpp::Time last_cmd_change_{0, 0, RCL_ROS_TIME};
  // stuck while driving forward (camera image does not change)
  double forward_stuck_time_ = 2.0, motion_min_ = 1.2, motion_avg_ = 5.0;
  bool driving_ = false;
  rclcpp::Time drive_since_{0, 0, RCL_ROS_TIME}, last_motion_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr motion_sub_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr obstacle_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<rover_interfaces::msg::HitEvent>::SharedPtr hit_pub_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr enable_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr calib_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace rover_behaviors
