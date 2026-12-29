#include "policy.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

#include "network.hpp"

namespace soccat {
namespace {

template <std::size_t N>
bool all_finite(const std::array<float, N>& v) noexcept {
  return std::ranges::all_of(v, [](float x) { return std::isfinite(x); });
}

template <std::size_t N>
std::array<float, N> mirror(const std::array<float, N>& v, const MirrorTable<N>& table) noexcept {
  std::array<float, N> out;
  for (std::size_t i = 0; i < N; ++i) out[i] = v[table.from[i]] * table.sign[i];
  return out;
}

}  // namespace

void Policy::reset() noexcept {
  last_action_.fill(0);
  phase_ = 0;
  mirrored_ = false;
}

void Policy::take_over(const Policy& other) noexcept {
  last_action_ = other.last_action_;
  phase_ = other.phase_;
  mirrored_ = false;
}

bool Policy::step(const Sensors& sensors, const Command& command, JointVec& offsets) noexcept {
  InputVec x{};  // the head and body slots stay zero: no policy uses them yet
  std::ranges::copy(sensors.gyro, x.begin() + kGyroAt);
  std::ranges::copy(sensors.gravity, x.begin() + kGravityAt);
  for (std::size_t i = 0; i < kJoints; ++i) x[kJointPosAt + i] = sensors.joint_pos[i] - model_->default_pos[i];
  std::ranges::copy(sensors.joint_vel, x.begin() + kJointVelAt);
  std::ranges::copy(last_action_, x.begin() + kLastActionAt);
  std::ranges::copy(command.twist, x.begin() + kTwistAt);
  x[kSitAt] = command.sit && model_->can_sit ? 1.0f : 0.0f;
  const double angle = 2 * std::numbers::pi * phase_;
  x[kClockAt] = static_cast<float>(std::sin(angle));
  x[kClockAt + 1] = static_cast<float>(std::cos(angle));
  if (!all_finite(x)) return false;  // ELU would turn minus infinity into an ordinary -1

  JointVec action;
  if (mirrored_) {
    JointVec other_side;
    run_network(*model_, mirror(x, model_->mirror_inputs), other_side);
    action = mirror(other_side, model_->mirror_joints);
  } else {
    run_network(*model_, x, action);
  }
  if (!all_finite(action)) return false;

  last_action_ = action;
  phase_ = std::fmod(phase_ + 1.0 / (model_->control_hz * model_->gait_period_s), 1.0);
  offsets = action;
  return true;
}

}  // namespace soccat
