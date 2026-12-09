// ImuMonitor — gyro + accelerometer logic for the motion nodes (no ROS dependency).
//   * calibration: while the robot stands still, average gyro (bias) and accel (offset/tilt)
//   * yaw rate: bias-corrected turn rate [rad/s], + = turning left
//   * turned angle: signed integration (noise cancels out), for "turn exactly 90 deg"
//   * hit detection: a collision = short, hard horizontal acceleration. The robot is pushed AWAY from
//     what it hit, so the obstacle is on the side OPPOSITE to the acceleration spike.
// Axes are phone (sensor) axes with a sign, e.g. up "+y", forward "-z", right "+x".
#pragma once

#include <string>

namespace rover_behaviors
{

enum class HitSide {kNone, kFront, kBack, kLeft, kRight};
const char * to_string(HitSide s);

struct ImuSample
{
  double t;                // s
  double wx, wy, wz;       // gyro [rad/s]
  double ax, ay, az;       // accelerometer [m/s^2]
};

class ImuMonitor
{
public:
  ImuMonitor(std::string up_axis, std::string forward_axis, std::string right_axis, double hit_threshold);

  void add_calibration_sample(const ImuSample & s);
  bool finish_calibration();          // false = no samples
  HitSide update(const ImuSample & s);  // side of a hit in this sample, or kNone

  double yaw_rate() const {return yaw_rate_;}
  double gyro_bias() const {return gyro_bias_;}
  double last_jump() const {return last_jump_;}
  double last_time() const {return last_t_;}
  bool has_data() const {return has_data_;}
  void reset_turned() {turned_ = 0.0;}
  double turned() const {return turned_;}   // signed rad since reset_turned()

private:
  static double pick(double x, double y, double z, const std::string & spec);

  std::string up_, fwd_, right_;
  double hit_threshold_;
  double gyro_sum_ = 0.0, fwd_sum_ = 0.0, right_sum_ = 0.0;
  int n_ = 0;
  double gyro_bias_ = 0.0, fwd_base_ = 0.0, right_base_ = 0.0;
  double yaw_rate_ = 0.0, turned_ = 0.0, last_jump_ = 0.0, last_t_ = 0.0;
  double last_hit_t_ = -10.0;
  double df_ = 0.0, dr_ = 0.0;   // smoothed horizontal acceleration (forward, right) [m/s^2]
  bool has_data_ = false;
};

}  // namespace rover_behaviors
