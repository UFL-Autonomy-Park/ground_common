#pragma once
#include <algorithm>
#include <cmath>

struct MotionLimits {
  double max_speed = 0.2, acceleration = 0.08;
  double max_yaw_rate = 0.6, yaw_acceleration = 0.8;
  double heading_rate = 1.0, filter_time = 0.15, heading_epsilon = 0.002;
  double kp = 1.0, kd = 0.1;
};

class MotionShaper {
public:
  struct Output { double speed, yaw_rate; };
  explicit MotionShaper(MotionLimits limits = {}) : limits_(limits) {}
  static double wrap(double angle) { return std::remainder(angle, 2.0*std::acos(-1.0)); }
  void reset() { initialized_ = false; vx_ = vy_ = speed_ = yaw_rate_ = 0.0; }
  Output step(double vx, double vy, double yaw, double yaw_velocity, double dt) {
    if (!initialized_) { heading_ = yaw; initialized_ = true; }
    const double alpha = -std::expm1(-dt/limits_.filter_time);
    vx_ += alpha*(vx-vx_); vy_ += alpha*(vy-vy_);
    const double norm = std::hypot(vx_, vy_);
    double desired_turn = 0.0;
    if (norm >= limits_.heading_epsilon) {
      heading_ = wrap(heading_ + bound(wrap(std::atan2(vy_,vx_)-heading_), limits_.heading_rate*dt));
      desired_turn = bound(limits_.kp*wrap(heading_-yaw)-limits_.kd*yaw_velocity, limits_.max_yaw_rate);
    }
    const double desired_speed = std::min(norm, limits_.max_speed)*std::max(0.0, std::cos(wrap(heading_-yaw)));
    speed_ += bound(desired_speed-speed_, limits_.acceleration*dt);
    yaw_rate_ += bound(desired_turn-yaw_rate_, limits_.yaw_acceleration*dt);
    return {speed_, yaw_rate_};
  }
private:
  static double bound(double value, double limit) { return std::max(-limit, std::min(limit,value)); }
  MotionLimits limits_;
  bool initialized_ = false;
  double vx_ = 0.0, vy_ = 0.0, heading_ = 0.0, speed_ = 0.0, yaw_rate_ = 0.0;
};
