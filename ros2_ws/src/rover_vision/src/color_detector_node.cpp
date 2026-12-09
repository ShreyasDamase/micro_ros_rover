#include "rover_vision/color_detector_node.hpp"

#include <cmath>

#include <algorithm>
#include <cstring>
#include <string>
#include <vector>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp_components/register_node_macro.hpp>

namespace rover_vision
{

ColorDetectorNode::ColorDetectorNode(const rclcpp::NodeOptions & options)
: Node("color_detector", options)
{
  publish_debug_ = declare_parameter<bool>("publish_debug", true);
  object_size_ = declare_parameter<double>("object_size", 0.057);        // Rubik's cube face [m]
  const double min_area = declare_parameter<double>("min_area", 400.0);  // px^2, smaller = noise
  K_.fx = declare_parameter<double>("fallback_fx", 596.43);             // used until camera_info arrives
  K_.fy = declare_parameter<double>("fallback_fy", 596.43);
  K_.cx = declare_parameter<double>("fallback_cx", 306.46);
  K_.cy = declare_parameter<double>("fallback_cy", 232.0);

  // Every colour has its OWN measured HSV range: <colour>_h, <colour>_s, <colour>_v = [min, max]
  // (defaults = built-in presets; measure with hsv_tuner, key 'p'). Red keeps its two hue ranges
  // (hue wraps at 0/180); only red_s and red_v are tunable.
  auto classes = ColorDetector::default_classes();
  for (auto & c : classes) {
    const auto & r0 = c.ranges.front();
    const auto s = declare_parameter<std::vector<int64_t>>(c.name + "_s",
        {static_cast<int64_t>(r0.lower[1]), static_cast<int64_t>(r0.upper[1])});
    const auto v = declare_parameter<std::vector<int64_t>>(c.name + "_v",
        {static_cast<int64_t>(r0.lower[2]), static_cast<int64_t>(r0.upper[2])});
    if (c.name == "red") {
      for (auto & r : c.ranges) {
        r.lower[1] = s[0]; r.upper[1] = s[1]; r.lower[2] = v[0]; r.upper[2] = v[1];
      }
      continue;
    }
    const auto h = declare_parameter<std::vector<int64_t>>(c.name + "_h",
        {static_cast<int64_t>(r0.lower[0]), static_cast<int64_t>(r0.upper[0])});
    c.ranges = {{cv::Scalar(h[0], s[0], v[0]), cv::Scalar(h[1], s[1], v[1])}};
  }
  ShapeFilter shape;
  shape.enabled = declare_parameter<bool>("cube_only", true);          // ignore non-cube objects
  shape.max_aspect = declare_parameter<double>("cube_max_aspect", 1.8);
  shape.min_fill = declare_parameter<double>("cube_min_fill", 0.55);
  shape.reject_border = declare_parameter<bool>("cube_reject_border", true);
  detector_ = std::make_unique<ColorDetector>(classes, min_area, 7, shape);

  image_sub_ = create_subscription<sensor_msgs::msg::CompressedImage>(
    "image/compressed", rclcpp::SensorDataQoS(),          // newest frame, no backlog
    [this](sensor_msgs::msg::CompressedImage::ConstSharedPtr msg) {on_image(msg);});
  info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
    "camera_info", rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {on_camera_info(msg);});
  detections_pub_ = create_publisher<rover_interfaces::msg::ColorDetectionArray>("detections", 10);
  debug_pub_ = create_publisher<sensor_msgs::msg::CompressedImage>("debug_image/compressed",
      rclcpp::SensorDataQoS());

  RCLCPP_INFO(get_logger(), "detecting red/orange/yellow/green/blue | image: %s | camera_info: %s",
    image_sub_->get_topic_name(), info_sub_->get_topic_name());
}

void ColorDetectorNode::on_camera_info(const sensor_msgs::msg::CameraInfo::ConstSharedPtr & msg)
{
  if (msg->k[0] <= 0.0 || msg->k[4] <= 0.0) {return;}  // uncalibrated camera_info (K all zero)
  const double old_fx = K_.fx;
  K_ = {msg->k[0], msg->k[4], msg->k[2], msg->k[5]};   // every message: a camera switch is picked up at once
  if (!have_camera_info_) {
    RCLCPP_INFO(get_logger(), "camera_info: fx %.1f fy %.1f cx %.1f cy %.1f (%ux%u)",
      K_.fx, K_.fy, K_.cx, K_.cy, msg->width, msg->height);
  } else if (std::fabs(K_.fx - old_fx) > 0.01 * old_fx) {
    // WARN so it shows even in the quiet launch: distances now use the new lens
    RCLCPP_WARN(get_logger(), "camera changed: fx %.1f -> %.1f px (horizontal view %.0f deg, %ux%u)",
      old_fx, K_.fx, 2.0 * std::atan(msg->width / (2.0 * K_.fx)) * 180.0 / M_PI, msg->width, msg->height);
  }
  have_camera_info_ = true;
}

void ColorDetectorNode::on_image(const sensor_msgs::msg::CompressedImage::ConstSharedPtr & msg)
{
  // Lyrical: uint8[] is a rosidl Buffer, not std::vector -> wrap its bytes for OpenCV (no copy)
  const cv::Mat jpeg(1, static_cast<int>(msg->data.size()), CV_8UC1,
    const_cast<uint8_t *>(msg->data.data()));
  cv::Mat frame = cv::imdecode(jpeg, cv::IMREAD_COLOR);
  if (frame.empty()) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "JPEG decode failed");
    return;
  }

  const auto detections = detector_->detect(frame);

  rover_interfaces::msg::ColorDetectionArray out;
  out.header = msg->header;            // same stamp + camera optical frame as the image
  std::string seen;
  for (const auto & d : detections) {
    // Pinhole model: an object of real width W at distance Z appears w = fx * W / Z pixels wide.
    // The face is square; close up the image edge cuts the box in one direction, so use the LONGER side.
    const int size_px = std::max(d.box.width, d.box.height);
    if (size_px <= 0) {continue;}
    rover_interfaces::msg::ColorDetection c;
    c.color = d.name;
    c.position.z = K_.fx * object_size_ / static_cast<double>(size_px);  // forward [m]
    c.position.x = (d.cx - K_.cx) * c.position.z / K_.fx;               // right   [m]
    c.position.y = (d.cy - K_.cy) * c.position.z / K_.fy;               // down    [m]
    c.size_px = static_cast<float>(size_px);
    c.area_px = static_cast<float>(d.area);
    out.detections.push_back(c);
    seen += cv::format("%s %.2fm  ", d.name.c_str(), c.position.z);
    if (publish_debug_) {
      cv::putText(frame, cv::format("%.2f m", c.position.z), d.box.br() + cv::Point(-60, 18),
        cv::FONT_HERSHEY_SIMPLEX, 0.6, {0, 0, 0}, 2);
    }
  }
  detections_pub_->publish(out);
  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000, "seen: %s%s",
    seen.empty() ? "-" : seen.c_str(), have_camera_info_ ? "" : " [fallback K]");

  if (publish_debug_ && debug_pub_->get_subscription_count() > 0) {  // only encode if someone watches
    detector_->draw(frame, detections, "");
    std::vector<uchar> buf;
    cv::imencode(".jpg", frame, buf, {cv::IMWRITE_JPEG_QUALITY, 70});
    sensor_msgs::msg::CompressedImage dbg;
    dbg.header = msg->header;
    dbg.format = "jpeg";
    dbg.data.resize(buf.size());
    std::memcpy(dbg.data.data(), buf.data(), buf.size());
    debug_pub_->publish(dbg);
  }
}

}  // namespace rover_vision

RCLCPP_COMPONENTS_REGISTER_NODE(rover_vision::ColorDetectorNode)
