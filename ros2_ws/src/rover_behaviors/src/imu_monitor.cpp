#include "rover_behaviors/imu_monitor.hpp"

#include <cmath>
#include <utility>

namespace rover_behaviors
{

const char * to_string(HitSide s)
{
  switch (s) {
    case HitSide::kFront: return "FRONT";
    case HitSide::kBack: return "BACK";
    case HitSide::kLeft: return "LEFT";
    case HitSide::kRight: return "RIGHT";
    default: return "NONE";
  }
}

ImuMonitor::ImuMonitor(std::string up_axis, std::string forward_axis, std::string right_axis,
  double hit_threshold)
: up_(std::move(up_axis)), fwd_(std::move(forward_axis)), right_(std::move(right_axis)),
  hit_threshold_(hit_threshold) {}

double ImuMonitor::pick(double x, double y, double z, const std::string & spec)
{
  const double sign = (!spec.empty() && spec[0] == '-') ? -1.0 : 1.0;
  const char a = spec.empty() ? 'y' : spec.back();
  return sign * (a == 'x' ? x : (a == 'z' ? z : y));
}

void ImuMonitor::add_calibration_sample(const ImuSample & s)
{
  gyro_sum_ += pick(s.wx, s.wy, s.wz, up_);
  fwd_sum_ += pick(s.ax, s.ay, s.az, fwd_);
  right_sum_ += pick(s.ax, s.ay, s.az, right_);
  ++n_;
  last_t_ = s.t;
  has_data_ = true;
}

bool ImuMonitor::finish_calibration()
{
  if (n_ == 0) {return false;}
  gyro_bias_ = gyro_sum_ / n_;
  fwd_base_ = fwd_sum_ / n_;
  right_base_ = right_sum_ / n_;
  return true;
}

HitSide ImuMonitor::update(const ImuSample & s)
{
  yaw_rate_ = pick(s.wx, s.wy, s.wz, up_) - gyro_bias_;
  const double dt = s.t - last_t_;
  if (has_data_ && dt > 0.0 && dt < 0.2) {turned_ += yaw_rate_ * dt;}  // signed: noise cancels
  last_t_ = s.t;
  has_data_ = true;

  // smooth the accelerometer (exponential average over ~6 samples ~ 15 ms at 390 Hz): single-sample
  // vibration spikes from the motors disappear, a real impact (lasts longer) stays
  const double alpha = 0.3;
  df_ = alpha * (pick(s.ax, s.ay, s.az, fwd_) - fwd_base_) + (1.0 - alpha) * df_;
  dr_ = alpha * (pick(s.ax, s.ay, s.az, right_) - right_base_) + (1.0 - alpha) * dr_;
  const double df = df_, dr = dr_;
  last_jump_ = std::hypot(df, dr);
  if (last_jump_ < hit_threshold_ || s.t - last_hit_t_ < 0.5) {return HitSide::kNone;}  // 0.5 s debounce
  last_hit_t_ = s.t;
  if (std::fabs(df) >= std::fabs(dr)) {
    return df < 0.0 ? HitSide::kFront : HitSide::kBack;   // pushed backwards -> hit in front
  }
  return dr < 0.0 ? HitSide::kRight : HitSide::kLeft;     // pushed left -> hit on the right
}

}  // namespace rover_behaviors
