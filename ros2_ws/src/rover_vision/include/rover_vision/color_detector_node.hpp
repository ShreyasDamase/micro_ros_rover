// ColorDetectorNode — perception: finds every Rubik's cube colour (except white) in the camera image.
//   sub  image/compressed        sensor_msgs/CompressedImage (JPEG)
//   sub  camera_info             sensor_msgs/CameraInfo (K: fx, fy, cx, cy)
//   pub  detections              rover_interfaces/ColorDetectionArray — biggest blob per colour, position
//                                in METRES in the camera optical frame (x right, y down, z forward).
//                                Pinhole model: z = fx * object_size / size_px
//   pub  debug_image/compressed  sensor_msgs/CompressedImage — boxes, labels, distances (only if subscribed)
// Which colour to drive to is NOT decided here — that is the job of the behaviour (go_to_color action).
#pragma once

#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <rover_interfaces/msg/color_detection_array.hpp>
#include "rover_vision/color_detector.hpp"

namespace rover_vision
{

struct PinholeIntrinsics
{
  double fx, fy, cx, cy;  // pixels, from CameraInfo K = [fx 0 cx; 0 fy cy; 0 0 1]
};

class ColorDetectorNode : public rclcpp::Node
{
public:
  explicit ColorDetectorNode(const rclcpp::NodeOptions & options);

private:
  void on_image(const sensor_msgs::msg::CompressedImage::ConstSharedPtr & msg);
  void on_camera_info(const sensor_msgs::msg::CameraInfo::ConstSharedPtr & msg);

  std::unique_ptr<ColorDetector> detector_;
  bool publish_debug_;
  double object_size_;          // real width of the object face [m]
  PinholeIntrinsics K_;         // fallback values until camera_info arrives
  bool have_camera_info_ = false;

  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Publisher<rover_interfaces::msg::ColorDetectionArray>::SharedPtr detections_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr debug_pub_;
};

}  // namespace rover_vision
