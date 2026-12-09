// Declares the shared turn-boost / recovery parameters on a node (same names in every behaviour).
#pragma once

#include <cmath>
#include <rclcpp/rclcpp.hpp>
#include "rover_behaviors/recovery_maneuver.hpp"

namespace rover_behaviors
{

inline RecoveryParams declare_recovery_params(rclcpp::Node & node, double base_turn_rate)
{
  RecoveryParams p;
  p.turn.base_rate = base_turn_rate;
  p.turn.max_rate = node.declare_parameter<double>("turn_boost_max", 6.0);       // rad/s
  p.turn.step = node.declare_parameter<double>("turn_boost_step", 0.75);         // rad/s per boost
  p.turn.stall_rate = node.declare_parameter<double>("turn_stall_rate", 0.3);    // rad/s = "not turning"
  p.turn.boost_after = node.declare_parameter<double>("turn_boost_after", 0.4);  // s
  p.turn.give_up_after = node.declare_parameter<double>("turn_give_up_after", 1.2);  // s at max power
  p.back_speed = node.declare_parameter<double>("recover_speed", 0.12);          // m/s
  p.back_time = node.declare_parameter<double>("recover_back_time", 0.6);        // s, grows per attempt
  p.turn_angle = node.declare_parameter<double>("recover_turn_deg", 70.0) * M_PI / 180.0;
  p.max_attempts = static_cast<int>(node.declare_parameter<int>("recover_attempts", 5));
  return p;
}

}  // namespace rover_behaviors
