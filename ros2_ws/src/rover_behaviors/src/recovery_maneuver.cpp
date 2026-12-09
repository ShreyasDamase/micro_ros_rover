#include "rover_behaviors/recovery_maneuver.hpp"

#include <algorithm>
#include <cmath>

namespace rover_behaviors
{

// ---------------------------------------------------------------------------------- TurnBooster
void TurnBooster::reset(double t)
{
  rate_ = p_.base_rate;
  stall_since_ = -1.0;
  last_change_ = t;
}

double TurnBooster::command(double t, double direction, double yaw_rate)
{
  const double speed = std::fabs(yaw_rate);
  if (speed < p_.stall_rate) {                             // not turning
    if (stall_since_ < 0.0) {stall_since_ = t;}
    if (t - stall_since_ >= p_.boost_after && t - last_change_ >= p_.boost_after && rate_ < p_.max_rate) {
      rate_ = std::min(p_.max_rate, rate_ + p_.step);      // more power
      last_change_ = t;
    }
  } else {
    stall_since_ = -1.0;
    // turning faster than asked (static friction overcome) -> give some power back, smoother turn
    if (speed > 1.2 * p_.base_rate && rate_ > p_.base_rate && t - last_change_ >= p_.boost_after) {
      rate_ = std::max(p_.base_rate, rate_ - p_.step);
      last_change_ = t;
    }
  }
  return (direction >= 0.0 ? 1.0 : -1.0) * rate_;
}

bool TurnBooster::exhausted(double t) const
{
  return rate_ >= p_.max_rate && stall_since_ >= 0.0 && t - std::max(stall_since_, last_change_) >= p_.give_up_after;
}

// ----------------------------------------------------------------------------- RecoveryManeuver
void RecoveryManeuver::start(double t, bool hit_from_back, double turn_dir)
{
  from_back_ = hit_from_back;
  preferred_dir_ = turn_dir >= 0.0 ? 1.0 : -1.0;
  attempt_ = 0;
  begin_back(t);
}

void RecoveryManeuver::begin_back(double t)
{
  phase_ = Phase::kBack;
  phase_start_ = t;
}

void RecoveryManeuver::begin_turn(double t, double heading, double dir)
{
  phase_ = Phase::kTurn;
  phase_start_ = t;
  turn_dir_ = dir;
  turn_start_heading_ = heading;
  booster_.reset(t);
}

void RecoveryManeuver::obstacle_behind(double t)
{
  if (phase_ == Phase::kBack) {
    phase_start_ = t - 1e3;                 // end the back-off now; update() starts the turn
  }
}

RecoveryManeuver::Command RecoveryManeuver::update(double t, double heading, double yaw_rate)
{
  Command c;
  if (phase_ == Phase::kBack) {
    const double back_time = p_.back_time * (1.0 + 0.5 * attempt_);
    if (t - phase_start_ < back_time) {
      c.linear = from_back_ ? p_.back_speed : -p_.back_speed;    // blind: just go
      return c;
    }
    tried_other_side_ = false;
    // alternate the first side on every attempt (wiggle out of a corner)
    begin_turn(t, heading, (attempt_ % 2 == 0) ? preferred_dir_ : -preferred_dir_);
  }
  if (phase_ == Phase::kTurn) {
    if (std::fabs(heading - turn_start_heading_) >= p_.turn_angle) {
      phase_ = Phase::kDone;
      return c;
    }
    if (booster_.exhausted(t) || t - phase_start_ > p_.turn_timeout) {
      if (!tried_other_side_) {                // this side is blocked: try the other one
        tried_other_side_ = true;
        begin_turn(t, heading, -turn_dir_);
      } else if (++attempt_ >= p_.max_attempts) {
        phase_ = Phase::kFailed;
        return c;
      } else {
        begin_back(t);                         // both sides blocked: back off further, try again
        c.linear = from_back_ ? p_.back_speed : -p_.back_speed;
        return c;
      }
    }
    c.angular = booster_.command(t, turn_dir_, yaw_rate);
  }
  return c;
}

const char * RecoveryManeuver::describe() const
{
  switch (phase_) {
    case Phase::kBack: return from_back_ ? "forward (hit from behind)" : "backing off";
    case Phase::kTurn: return turn_dir_ > 0 ? "turning left" : "turning right";
    case Phase::kDone: return "free";
    case Phase::kFailed: return "gave up";
    default: return "idle";
  }
}

}  // namespace rover_behaviors
