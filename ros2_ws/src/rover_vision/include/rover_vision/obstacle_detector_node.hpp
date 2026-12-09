// ObstacleDetectorNode — camera-only obstacle detection for a robot on a plain light floor.
//   sub  image/compressed        sensor_msgs/CompressedImage (JPEG)
//   pub  obstacle_ahead          std_msgs/Bool     true = the corridor in front of the robot is blocked
//   pub  blocked_ratio           std_msgs/Float32  0..1 share of the corridor that is not floor
//   pub  blocked_left/right      std_msgs/Float32  same for the left / right half (which way is freer)
//   pub  image_motion            std_msgs/Float32  mean grey difference to the previous frame (0..255);
//                                ~0 while driving = the robot is not really moving (stuck/pushing)
//   pub  debug_image/compressed  sensor_msgs/CompressedImage  corridor + obstacle pixels (only if subscribed)
//
// Idea (no distance sensor needed): the floor is white/light grey (low saturation, high value).
// In the lower part of the image, straight ahead ("corridor"), every pixel that is NOT floor and NOT a
// strongly coloured target (the Rubik's cube faces) counts as obstacle. If more than `blocked_threshold`
// of the corridor is obstacle -> obstacle_ahead = true.
// Limits: needs a uniform light floor; floor-coloured obstacles are invisible; dark shadows count as obstacle.
#pragma once

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <opencv2/core.hpp>

namespace rover_vision
{

class ObstacleDetectorNode : public rclcpp::Node
{
public:
  explicit ObstacleDetectorNode(const rclcpp::NodeOptions & options);

private:
  void on_image(const sensor_msgs::msg::CompressedImage::ConstSharedPtr & msg);

  // parameters
  double roi_top_, roi_bottom_, corridor_width_;  // fractions of the image
  int floor_s_max_, floor_v_min_;                 // HSV limits of the floor
  int target_s_min_;                              // saturation >= this = coloured target, not obstacle
  double blocked_threshold_;
  bool publish_debug_;

  cv::Mat hsv_, floor_mask_, colored_mask_, obstacle_mask_, kernel_;
  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr image_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr obstacle_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr ratio_pub_, left_pub_, right_pub_, motion_pub_;
  cv::Mat prev_small_;   // previous frame, 80x60 grey (for image_motion)
  // floor learning (startup + service ~/learn_floor)
  bool learn_floor_ = true, learning_ = false;
  int learn_frames_ = 30, learned_frames_ = 0;
  double s_sum_ = 0.0, s_sq_ = 0.0, v_sum_ = 0.0, v_sq_ = 0.0;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr calib_srv_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr debug_pub_;
};

}  // namespace rover_vision
