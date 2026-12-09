// HSV tuner: measure the real HSV of each colour under your light.
//  - Left-click a spot: prints the AVERAGE and min/max HSV of an 11x11 patch around it
//    (much more reliable than a single pixel) and a suggested range for that colour.
//  - Move the 6 sliders until only your object is white in the mask (right half).
//  - Key 'p': print the current slider range (copy it into color_following_node params).
//  - Key 'q': quit.
#include <algorithm>
#include <cstdio>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/highgui.hpp>

class HsvTuner : public rclcpp::Node {
public:
  HsvTuner() : Node("hsv_tuner") {
    const auto topic = declare_parameter<std::string>("image_topic", "/asr_android_22/camera/image/compressed");
    // SensorDataQoS = BEST_EFFORT, small queue: always the newest frame, never a growing backlog.
    sub_ = create_subscription<sensor_msgs::msg::CompressedImage>(
      topic, rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::CompressedImage::ConstSharedPtr msg) { last_msg = msg; });  // cheap: just keep the newest
    RCLCPP_INFO(get_logger(), "listening on %s", topic.c_str());
  }
  sensor_msgs::msg::CompressedImage::ConstSharedPtr last_msg;  // newest message, decoded in the GUI loop

private:
  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr sub_;
};

static cv::Mat g_hsv;          // latest HSV image (read by the mouse callback)
static const int PATCH = 5;    // half size -> 11x11 patch

static void on_mouse(int event, int x, int y, int, void *) {
  if (event != cv::EVENT_LBUTTONDOWN || g_hsv.empty() || x >= g_hsv.cols || y >= g_hsv.rows) return;
  const cv::Rect r = cv::Rect(x - PATCH, y - PATCH, 2 * PATCH + 1, 2 * PATCH + 1) &
                     cv::Rect(0, 0, g_hsv.cols, g_hsv.rows);              // clip at the image border
  const cv::Mat patch = g_hsv(r);
  const cv::Scalar mean = cv::mean(patch);
  std::vector<cv::Mat> ch;
  cv::split(patch, ch);
  double mn[3], mx[3];
  for (int i = 0; i < 3; ++i) cv::minMaxLoc(ch[i], &mn[i], &mx[i]);
  // suggestion: hue +-8 around the patch, saturation/value from 70% of the patch minimum
  const int h_lo = std::max(0, static_cast<int>(mn[0]) - 8), h_hi = std::min(179, static_cast<int>(mx[0]) + 8);
  const int s_lo = static_cast<int>(mn[1] * 0.7), v_lo = static_cast<int>(mn[2] * 0.7);
  std::printf("click (%3d,%3d)  mean H %5.1f S %5.1f V %5.1f | min H%3.0f S%3.0f V%3.0f  max H%3.0f S%3.0f V%3.0f"
              "  -> try H %d-%d  S %d-255  V %d-255\n",
              x, y, mean[0], mean[1], mean[2], mn[0], mn[1], mn[2], mx[0], mx[1], mx[2], h_lo, h_hi, s_lo, v_lo);
  std::fflush(stdout);
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<HsvTuner>();

  const std::string win = "hsv_tuner";
  cv::namedWindow(win);
  const char *names[6] = {"H min", "H max", "S min", "S max", "V min", "V max"};
  const int start[6] = {8, 22, 120, 255, 100, 255};   // orange starting point
  const int top[6] = {179, 179, 255, 255, 255, 255};
  for (int i = 0; i < 6; ++i) cv::createTrackbar(names[i], win, nullptr, top[i]);
  cv::setMouseCallback(win, on_mouse);
  auto get = [&](const char *n) { return cv::getTrackbarPos(n, win); };

  cv::Mat frame, mask, mask_bgr, view;   // allocated once, reused every frame
  bool sliders_set = false;

  while (rclcpp::ok()) {
    rclcpp::spin_some(node);                                     // deliver new camera messages

    if (node->last_msg) {                                        // work ONLY when a new frame arrived
      const auto msg = node->last_msg;
      node->last_msg.reset();
      // Lyrical: uint8[] is a rosidl Buffer, not std::vector -> wrap its bytes for OpenCV (no copy)
      const cv::Mat jpeg(1, static_cast<int>(msg->data.size()), CV_8UC1, const_cast<uint8_t *>(msg->data.data()));
      frame = cv::imdecode(jpeg, cv::IMREAD_COLOR);
      if (!frame.empty()) {
        cv::GaussianBlur(frame, frame, cv::Size(5, 5), 0);      // smooth sensor noise before thresholding
        cv::cvtColor(frame, g_hsv, cv::COLOR_BGR2HSV);
        const cv::Scalar lower(get("H min"), get("S min"), get("V min"));
        const cv::Scalar upper(get("H max"), get("S max"), get("V max"));
        cv::inRange(g_hsv, lower, upper, mask);
        const double pct = 100.0 * cv::countNonZero(mask) / static_cast<double>(mask.total());
        cv::cvtColor(mask, mask_bgr, cv::COLOR_GRAY2BGR);
        cv::putText(mask_bgr, cv::format("in range: %.1f%% of image", pct), {10, 25},
                    cv::FONT_HERSHEY_SIMPLEX, 0.7, {0, 255, 255}, 2);
        cv::hconcat(frame, mask_bgr, view);                       // [camera | mask]
        cv::imshow(win, view);
        if (!sliders_set) {                                      // Qt ignores positions set before the first imshow
          for (int i = 0; i < 6; ++i) cv::setTrackbarPos(names[i], win, start[i]);
          sliders_set = true;
        }
      }
    }

    const int key = cv::waitKey(5) & 0xFF;                       // redraw + keys; sleeps ~5 ms (no busy loop)
    if (key == 'p') {
      std::printf("RANGE  h_min:=%d h_max:=%d s_min:=%d s_max:=%d v_min:=%d v_max:=%d\n",
                  get("H min"), get("H max"), get("S min"), get("S max"), get("V min"), get("V max"));
      std::fflush(stdout);
    }
    if (key == 'q') break;
  }
  cv::destroyAllWindows();
  rclcpp::shutdown();
  return 0;
}
