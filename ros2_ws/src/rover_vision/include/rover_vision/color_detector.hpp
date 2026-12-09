// ColorDetector — pure OpenCV colour-blob detection (no ROS dependency, unit-testable).
#pragma once

#include <string>
#include <vector>
#include <opencv2/core.hpp>

namespace rover_vision
{

struct HsvRange
{
  cv::Scalar lower;  // OpenCV HSV: H 0-179, S 0-255, V 0-255
  cv::Scalar upper;
};

struct ColorClass
{
  std::string name;
  std::vector<HsvRange> ranges;  // red needs two ranges (hue wraps at 0/180)
  cv::Scalar draw_bgr;           // box colour in the debug image
};

struct Detection
{
  std::string name;
  double area = 0.0;  // px^2
  double cx = 0.0;    // centroid x [px]
  double cy = 0.0;    // centroid y [px]
  cv::Rect box;
};

// Only blobs shaped like a cube face count: roughly square and solidly filled. A big bag, chair or
// wall of the same colour is irregular or not square -> ignored, so the robot only goes to cubes.
struct ShapeFilter
{
  bool enabled = true;
  double max_aspect = 1.8;      // longer / shorter side of the bounding box (square = 1.0)
  double min_fill = 0.55;       // blob area / bounding-box area (square face ~0.8, a ring or L ~0.4)
  bool reject_border = true;    // touching the image border = only partly visible, size unknown
};

class ColorDetector
{
public:
  ColorDetector(std::vector<ColorClass> classes, double min_area, int kernel_size = 7,
    ShapeFilter shape = {});

  // Biggest CUBE-SHAPED blob of every colour class found in a BGR image.
  std::vector<Detection> detect(const cv::Mat & bgr);

  // Draw boxes + labels; the target colour gets a thicker box and a centroid dot.
  void draw(cv::Mat & bgr, const std::vector<Detection> & detections, const std::string & target) const;

  // Starting HSV ranges for the Rubik's cube colours — white is left out on purpose
  // (the floor is white). Measure your own with hsv_tuner.
  static std::vector<ColorClass> default_classes();

  std::vector<ColorClass> & classes() {return classes_;}

private:
  Detection biggest_blob(const ColorClass & c);
  bool cube_shaped(const std::vector<cv::Point> & contour, double area, const cv::Rect & box) const;

  std::vector<ColorClass> classes_;
  double min_area_;
  ShapeFilter shape_;
  cv::Mat kernel_, blurred_, hsv_, mask_, part_;  // reused every frame (no re-allocation)
};

}  // namespace rover_vision
