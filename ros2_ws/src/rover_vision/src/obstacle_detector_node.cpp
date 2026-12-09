#include "rover_vision/obstacle_detector_node.hpp"

#include <algorithm>
#include <cstring>
#include <vector>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp_components/register_node_macro.hpp>

namespace rover_vision
{

ObstacleDetectorNode::ObstacleDetectorNode(const rclcpp::NodeOptions & options)
: Node("obstacle_detector", options)
{
  roi_top_ = declare_parameter<double>("roi_top", 0.60);          // corridor starts at 60% of image height
  roi_bottom_ = declare_parameter<double>("roi_bottom", 0.98);
  corridor_width_ = declare_parameter<double>("corridor_width", 0.50);  // middle 50% of the width
  floor_s_max_ = declare_parameter<int>("floor_s_max", 50);       // floor: low saturation ...
  floor_v_min_ = declare_parameter<int>("floor_v_min", 120);      // ... and bright
  target_s_min_ = declare_parameter<int>("target_s_min", 120);    // cube faces are strongly coloured
  blocked_threshold_ = declare_parameter<double>("blocked_threshold", 0.25);
  publish_debug_ = declare_parameter<bool>("publish_debug", true);
  kernel_ = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(5, 5));

  image_sub_ = create_subscription<sensor_msgs::msg::CompressedImage>(
    "image/compressed", rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::CompressedImage::ConstSharedPtr msg) {on_image(msg);});
  obstacle_pub_ = create_publisher<std_msgs::msg::Bool>("obstacle_ahead", 10);
  ratio_pub_ = create_publisher<std_msgs::msg::Float32>("blocked_ratio", 10);
  left_pub_ = create_publisher<std_msgs::msg::Float32>("blocked_left", 10);
  motion_pub_ = create_publisher<std_msgs::msg::Float32>("image_motion", 10);
  right_pub_ = create_publisher<std_msgs::msg::Float32>("blocked_right", 10);
  debug_pub_ = create_publisher<sensor_msgs::msg::CompressedImage>("debug_image/compressed",
      rclcpp::SensorDataQoS());
  learn_floor_ = declare_parameter<bool>("learn_floor", true);     // learn the floor look at startup
  learn_frames_ = declare_parameter<int>("learn_frames", 30);       // ~1 s at 30 fps
  calib_srv_ = create_service<std_srvs::srv::Trigger>("~/learn_floor",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
        learned_frames_ = 0;
        s_sum_ = s_sq_ = v_sum_ = v_sq_ = 0.0;
        learning_ = true;
        res->success = true;
        res->message = "learning the floor: keep the floor in front of the robot clear";
      });
  learning_ = learn_floor_;
  RCLCPP_INFO(get_logger(), "corridor rows %.0f-%.0f%%, width %.0f%% | floor S<=%d V>=%d | blocked > %.0f%%",
    roi_top_ * 100, roi_bottom_ * 100, corridor_width_ * 100, floor_s_max_, floor_v_min_,
    blocked_threshold_ * 100);
}

void ObstacleDetectorNode::on_image(const sensor_msgs::msg::CompressedImage::ConstSharedPtr & msg)
{
  // Lyrical: uint8[] is a rosidl Buffer -> wrap its bytes for OpenCV (no copy)
  const cv::Mat jpeg(1, static_cast<int>(msg->data.size()), CV_8UC1,
    const_cast<uint8_t *>(msg->data.data()));
  cv::Mat frame = cv::imdecode(jpeg, cv::IMREAD_COLOR);
  if (frame.empty()) {return;}

  // image motion: mean absolute difference between this and the previous frame (small grey copy).
  // Driving forward changes the picture; ~0 while "driving" means the robot is not really moving.
  cv::Mat small;
  cv::resize(frame, small, cv::Size(80, 60), 0, 0, cv::INTER_AREA);
  cv::cvtColor(small, small, cv::COLOR_BGR2GRAY);
  if (!prev_small_.empty()) {
    cv::Mat diff;
    cv::absdiff(small, prev_small_, diff);
    std_msgs::msg::Float32 m;
    m.data = static_cast<float>(cv::mean(diff)[0]);
    motion_pub_->publish(m);
  }
  prev_small_ = small;

  // corridor = lower-middle part of the image, the floor right in front of the robot
  const int x0 = static_cast<int>(frame.cols * (1.0 - corridor_width_) / 2.0);
  const int y0 = static_cast<int>(frame.rows * roi_top_);
  const int y1 = static_cast<int>(frame.rows * roi_bottom_);
  const cv::Rect roi(x0, y0, frame.cols - 2 * x0, std::max(1, y1 - y0));

  cv::cvtColor(frame(roi), hsv_, cv::COLOR_BGR2HSV);

  // Learn the floor: while the corridor is clear (at startup / on ~/learn_floor), measure the floor's
  // saturation and brightness, then accept anything within mean +/- 3 std (+ margin) as floor.
  if (learning_) {
    cv::Scalar mean, stddev;
    cv::meanStdDev(hsv_, mean, stddev);
    s_sum_ += mean[1]; s_sq_ += stddev[1];
    v_sum_ += mean[2]; v_sq_ += stddev[2];
    if (++learned_frames_ >= learn_frames_) {
      const double s_mean = s_sum_ / learned_frames_, s_std = s_sq_ / learned_frames_;
      const double v_mean = v_sum_ / learned_frames_, v_std = v_sq_ / learned_frames_;
      floor_s_max_ = static_cast<int>(std::min(255.0, s_mean + 3.0 * s_std + 15.0));
      floor_v_min_ = static_cast<int>(std::max(0.0, v_mean - 3.0 * v_std - 25.0));
      learning_ = false;
      RCLCPP_INFO(get_logger(), "floor learned: S %.0f+-%.0f V %.0f+-%.0f -> floor = S<=%d and V>=%d",
        s_mean, s_std, v_mean, v_std, floor_s_max_, floor_v_min_);
    }
    return;   // no obstacle decisions while learning
  }
  cv::inRange(hsv_, cv::Scalar(0, 0, floor_v_min_), cv::Scalar(179, floor_s_max_, 255), floor_mask_);
  cv::inRange(hsv_, cv::Scalar(0, target_s_min_, 60), cv::Scalar(179, 255, 255), colored_mask_);
  obstacle_mask_ = ~(floor_mask_ | colored_mask_);                      // not floor, not a coloured target
  cv::morphologyEx(obstacle_mask_, obstacle_mask_, cv::MORPH_OPEN, kernel_);  // drop specks / floor texture

  const float ratio = static_cast<float>(cv::countNonZero(obstacle_mask_)) /
    static_cast<float>(obstacle_mask_.total());
  const bool blocked = ratio > blocked_threshold_;

  std_msgs::msg::Bool b;
  b.data = blocked;
  obstacle_pub_->publish(b);
  std_msgs::msg::Float32 r;
  r.data = ratio;
  ratio_pub_->publish(r);
  // left / right half of the corridor -> tells a behaviour which way is freer
  const int half = obstacle_mask_.cols / 2;
  const cv::Mat left = obstacle_mask_(cv::Rect(0, 0, half, obstacle_mask_.rows));
  const cv::Mat right = obstacle_mask_(cv::Rect(half, 0, obstacle_mask_.cols - half, obstacle_mask_.rows));
  r.data = static_cast<float>(cv::countNonZero(left)) / static_cast<float>(left.total());
  left_pub_->publish(r);
  r.data = static_cast<float>(cv::countNonZero(right)) / static_cast<float>(right.total());
  right_pub_->publish(r);
  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "corridor %.0f%% blocked -> %s",
    ratio * 100.0f, blocked ? "OBSTACLE" : "free");

  if (publish_debug_ && debug_pub_->get_subscription_count() > 0) {
    cv::Mat red(roi.size(), CV_8UC3, cv::Scalar(0, 0, 255));
    red.copyTo(frame(roi), obstacle_mask_);                               // paint obstacle pixels red
    cv::rectangle(frame, roi, blocked ? cv::Scalar(0, 0, 255) : cv::Scalar(0, 200, 0), 2);
    cv::putText(frame, cv::format("%s %.0f%%", blocked ? "OBSTACLE" : "free", ratio * 100.0f),
      roi.tl() + cv::Point(5, -8), cv::FONT_HERSHEY_SIMPLEX, 0.7,
      blocked ? cv::Scalar(0, 0, 255) : cv::Scalar(0, 200, 0), 2);
    std::vector<uchar> buf;
    cv::imencode(".jpg", frame, buf, {cv::IMWRITE_JPEG_QUALITY, 70});
    sensor_msgs::msg::CompressedImage out;
    out.header = msg->header;
    out.format = "jpeg";
    out.data.resize(buf.size());
    std::memcpy(out.data.data(), buf.data(), buf.size());
    debug_pub_->publish(out);
  }
}

}  // namespace rover_vision

RCLCPP_COMPONENTS_REGISTER_NODE(rover_vision::ObstacleDetectorNode)
