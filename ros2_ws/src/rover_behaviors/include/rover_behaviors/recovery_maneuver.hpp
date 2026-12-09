// "Blind intelligence" for a robot without distance sensors (no ROS dependency).
//
// TurnBooster — turn in place with JUST enough power. Starts at the base turn rate; while the gyro
//   sees no rotation it raises the command step by step up to max_rate (more motor duty). Once the
//   robot turns briskly it steps back down again. exhausted() = full power and still no rotation.
//
// RecoveryManeuver — what to do after a hit or "stuck" report, in order of priority:
//   1. BACK  blindly reverse a little (away from the hit side; forward if the hit came from behind).
//            No sensor can confirm it, so it is time-based and grows with every attempt.
//   2. TURN  rotate ~turn_angle (gyro-measured) with the TurnBooster, toward the preferred side.
//            Gyro says "not turning" even at full power -> try the OTHER side.
//            Both sides fail -> next attempt: back off further, then turn again.
//   done()   = turned far enough: free, the behaviour continues.
//   failed() = max_attempts used up: give up and ask a human.
#pragma once

#include <cstdint>

namespace rover_behaviors
{

struct TurnBoosterParams
{
  double base_rate = 2.5;      // rad/s first try
  double max_rate = 6.0;       // rad/s ceiling (6 rad/s = wheel 0.5 m/s = motor duty ~0.78)
  double step = 0.75;          // rad/s added per boost
  double stall_rate = 0.3;     // |gyro| below this = not turning
  double boost_after = 0.4;    // s of no rotation before the next boost
  double give_up_after = 1.2;  // s at max_rate with no rotation -> exhausted
};

class TurnBooster
{
public:
  explicit TurnBooster(TurnBoosterParams p = {}) : p_(p), rate_(p.base_rate) {}
  void set_params(const TurnBoosterParams & p) {p_ = p; rate_ = p.base_rate;}
  void reset(double t);                                   // a new turn starts at base power
  double command(double t, double direction, double yaw_rate);   // signed rad/s to send
  bool exhausted(double t) const;
  double rate() const {return rate_;}

private:
  TurnBoosterParams p_;
  double rate_;
  double stall_since_ = -1.0, last_change_ = 0.0;
};

struct RecoveryParams
{
  double back_speed = 0.12;    // m/s
  double back_time = 0.6;      // s, first attempt (then +50% per attempt)
  double turn_angle = 1.2;     // rad (~70 deg)
  double turn_timeout = 6.0;   // s per turn direction
  int max_attempts = 5;
  TurnBoosterParams turn;
};

class RecoveryManeuver
{
public:
  enum class Phase {kIdle, kBack, kTurn, kDone, kFailed};
  struct Command {double linear = 0.0, angular = 0.0;};

  explicit RecoveryManeuver(RecoveryParams p = {}) : p_(p), booster_(p.turn) {}
  void set_params(const RecoveryParams & p) {p_ = p; booster_.set_params(p.turn);}

  // hit_from_back: the obstacle is behind (back off forward instead).
  // turn_dir: preferred first turn, +1 left / -1 right (freer side, side of the target, ...)
  void start(double t, bool hit_from_back, double turn_dir);
  void obstacle_behind(double t);                  // a hit while reversing: stop backing, turn now
  Command update(double t, double heading, double yaw_rate);   // heading: gyro-integrated rad

  bool active() const {return phase_ == Phase::kBack || phase_ == Phase::kTurn;}
  bool done() const {return phase_ == Phase::kDone;}
  bool failed() const {return phase_ == Phase::kFailed;}
  Phase phase() const {return phase_;}
  int attempt() const {return attempt_;}
  const char * describe() const;                  // short text for logs

private:
  void begin_back(double t);
  void begin_turn(double t, double heading, double dir);

  RecoveryParams p_;
  TurnBooster booster_;
  Phase phase_ = Phase::kIdle;
  bool from_back_ = false, tried_other_side_ = false;
  double preferred_dir_ = 1.0, turn_dir_ = 1.0;
  double phase_start_ = 0.0, turn_start_heading_ = 0.0;
  int attempt_ = 0;
};

}  // namespace rover_behaviors
