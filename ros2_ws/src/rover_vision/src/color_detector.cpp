#include "rover_vision/color_detector.hpp"

#include <algorithm>
#include <utility>
#include <opencv2/imgproc.hpp>
#include <opencv2/geometry.hpp>  // OpenCV 5: contourArea, moments, boundingRect moved here from imgproc

namespace rover_vision
{

ColorDetector::ColorDetector(std::vector<ColorClass> classes, double min_area, int kernel_size,
  ShapeFilter shape)
: classes_(std::move(classes)), min_area_(min_area), shape_(shape)
{
  kernel_ = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(kernel_size, kernel_size));
}

std::vector<ColorClass> ColorDetector::default_classes()
{
  // Rubik's cube colours without white (white floor would be detected everywhere).
  return {
    {"red", {{{0, 120, 70}, {7, 255, 255}}, {{170, 120, 70}, {179, 255, 255}}}, {0, 0, 255}},
    {"orange", {{{8, 120, 100}, {22, 255, 255}}}, {0, 140, 255}},
    {"yellow", {{{23, 100, 120}, {35, 255, 255}}}, {0, 255, 255}},
    {"green", {{{36, 80, 60}, {85, 255, 255}}}, {0, 200, 0}},
    {"blue", {{{86, 100, 60}, {128, 255, 255}}}, {255, 120, 0}},
  };
}

std::vector<Detection> ColorDetector::detect(const cv::Mat & bgr)
{
  // Pipeline: blur -> HSV -> (per colour) inRange -> CLOSE -> OPEN -> contours -> biggest -> centroid
  cv::GaussianBlur(bgr, blurred_, cv::Size(5, 5), 0);
  cv::cvtColor(blurred_, hsv_, cv::COLOR_BGR2HSV);
  std::vector<Detection> out;
  for (const auto & c : classes_) {
    Detection d = biggest_blob(c);
    if (d.area > 0.0) {out.push_back(std::move(d));}
  }
  return out;
}

Detection ColorDetector::biggest_blob(const ColorClass & c)
{
  mask_ = cv::Mat::zeros(hsv_.size(), CV_8UC1);
  for (const auto & r : c.ranges) {   // OR all ranges (red has two)
    cv::inRange(hsv_, r.lower, r.upper, part_);
    mask_ |= part_;
  }
  cv::morphologyEx(mask_, mask_, cv::MORPH_CLOSE, kernel_);  // join the stickers across the black grid
  cv::morphologyEx(mask_, mask_, cv::MORPH_OPEN, kernel_);   // remove small specks

  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(mask_, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

  Detection best;
  best.name = c.name;
  for (const auto & ct : contours) {
    const double a = cv::contourArea(ct);
    if (a < min_area_ || a <= best.area) {continue;}
    const cv::Rect box = cv::boundingRect(ct);
    if (!cube_shaped(ct, a, box)) {continue;}            // same colour, but not a cube face
    const cv::Moments m = cv::moments(ct);
    if (m.m00 <= 0.0) {continue;}
    best.area = a;
    best.cx = m.m10 / m.m00;
    best.cy = m.m01 / m.m00;
    best.box = box;
  }
  return best;
}

bool ColorDetector::cube_shaped(const std::vector<cv::Point> &, double area, const cv::Rect & box) const
{
  if (!shape_.enabled) {return true;}
  const double w = box.width, h = box.height;
  if (w <= 0 || h <= 0) {return false;}
  const double aspect = std::max(w, h) / std::min(w, h);
  if (aspect > shape_.max_aspect) {return false;}        // long / flat: furniture edge, cable, wall strip
  if (area / (w * h) < shape_.min_fill) {return false;}  // irregular: bag, cloth, shadowed shape
  if (shape_.reject_border) {
    const int m = 2;                                     // px margin
    if (box.x <= m || box.y <= m || box.x + box.width >= mask_.cols - m ||
      box.y + box.height >= mask_.rows - m) {return false;}   // cut off: real size unknown
  }
  return true;
}

void ColorDetector::draw(cv::Mat & bgr, const std::vector<Detection> & detections,
  const std::string & target) const
{
  cv::line(bgr, {bgr.cols / 2, 0}, {bgr.cols / 2, bgr.rows}, {200, 200, 200}, 1);  // image centre
  for (const auto & d : detections) {
    cv::Scalar col{255, 255, 255};
    for (const auto & c : classes_) {if (c.name == d.name) {col = c.draw_bgr;}}
    const bool is_target = (d.name == target);
    cv::rectangle(bgr, d.box, col, is_target ? 3 : 1);
    cv::putText(bgr, d.name, d.box.tl() + cv::Point(0, -6), cv::FONT_HERSHEY_SIMPLEX, 0.6, col, 2);
    if (is_target) {
      cv::circle(bgr, {static_cast<int>(d.cx), static_cast<int>(d.cy)}, 6, {0, 0, 0}, -1);
    }
  }
}

}  // namespace rover_vision
