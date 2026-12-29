#include "controller.hpp"

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <numbers>

namespace soccat {
namespace {

constexpr double kDegree = std::numbers::pi / 180;

constexpr double kArmSeconds = 2.0;
constexpr float kArmMargin = 0.35f;           // rad outside its range: wrong servo ID, direction or zero
constexpr std::uint32_t kReadFailsMax = 10;   // 0.2 s without sensors: let go
constexpr double kHealthSeconds = 1.0;
constexpr int kPowerTroubleMax = 5;           // checks in a row, one a second: not just a step's current peak
constexpr int kSitDownChecks = 3;             // of those, left to sit down before letting go

constexpr double kFallCos = 0.5;
const double kUpCos = std::cos(25 * kDegree);
constexpr double kUpSeconds = 0.6, kGetUpSeconds = 30.0;

constexpr double kKickHoldSeconds = 0.4, kKickSeconds = 1.5;
constexpr double kPostureSeconds = 2.0;       // sitting down or standing up

// Told to walk without turning, it steers back to the way it faced: alone the walker curves 2-4 degrees a second.
constexpr double kHoldP = 1.5, kHoldI = 0.5, kHoldMax = 0.4;  // rad/s per rad, per rad s; rad/s at most
constexpr double kHoldSumMax = 0.4;
constexpr double kHoldSettleSeconds = 0.3, kHoldLetGo = 60 * kDegree;

constexpr double kGestureSpeed = 4.0;         // rad/s
constexpr float kHeadRightMax = -0.30f;       // rad, while walking
constexpr double kHeadStartSeconds = 0.6;

// With ease_end_stops: how far ahead of the joint a target may lie, as a multiple of what is left to the limit.
constexpr float kEase = 4;
constexpr float kFarthestTarget = 2.9f;       // rad, a little inside the servo's own range

enum Upper : std::size_t { kNeckYaw = 0, kLeftShoulderPitch = 2, kRightShoulderPitch = 4 };

double wrap(double a) {
  a = std::fmod(a + std::numbers::pi, 2 * std::numbers::pi);
  return (a < 0 ? a + 2 * std::numbers::pi : a) - std::numbers::pi;
}

double smooth(double k) { return k * k * (3 - 2 * k); }

}  // namespace

Controller::Controller(RobotIo& io, const PolicySet& policies, const Safety& safety, EventLog& log, double now)
    : io_(io),
      model_(*policies.main),
      safety_(safety),
      log_(log),
      dt_(1.0 / policies.main->control_hz),
      main_(*policies.main),
      health_at_(now - kHealthSeconds),
      request_at_(now),
      posture_at_(now - kPostureSeconds),
      target_(policies.main->default_pos) {
  for (const Model* m : {policies.stairs, policies.kick})
    if (m && (m->joint_names != model_.joint_names || m->servo_ids != model_.servo_ids ||
              m->default_pos != model_.default_pos || m->control_hz != model_.control_hz))
      throw ModelError("the policy files are not all for the same robot");
  if (policies.stairs) stairs_.emplace(*policies.stairs);
  if (policies.kick) kick_.emplace(*policies.kick);
  for (std::size_t i = 0; i < kUpper; ++i) {
    const auto found = std::ranges::find(model_.joint_names, kUpperJoints[i]);
    if (found == model_.joint_names.end()) throw ModelError("the model has no joint " + std::string(kUpperJoints[i]));
    upper_at_[i] = static_cast<std::size_t>(found - model_.joint_names.begin());
  }
  std::snprintf(why_limp_.data(), why_limp_.size(), "just started");
}

void Controller::log(double now, const char* format, ...) noexcept {
  Text text;
  va_list args;
  va_start(args, format);
  std::vsnprintf(text.data(), text.size(), format, args);
  va_end(args);
  log_.event(now, text.data());
}

std::string Controller::arm(double now) {
  if (mode_ != Mode::limp) return "";
  if (!safety_.calibrated) return "this robot is not calibrated: run `soccat.py calibrate` first";
  if (!reading_ || read_fails_) return std::string("no sensor data (") + why_limp_.data() + ")";
  if (!io_.read_health(health_)) return "cannot read the servos' voltage and temperature";
  char text[160];
  if (health_.volts < safety_.min_volts) {
    std::snprintf(text, sizeof text, "servo supply too low: %.1f V (needs %g)", health_.volts, safety_.min_volts);
    return text;
  }
  if (health_.volts > safety_.max_volts) {
    std::snprintf(text, sizeof text, "servo supply too high: %.1f V (at most %g)", health_.volts, safety_.max_volts);
    return text;
  }
  if (const int hottest = std::ranges::max(health_.celsius); hottest >= safety_.max_celsius)
    return "a servo is too hot: " + std::to_string(hottest) + " deg C";
  std::string far;
  for (std::size_t i = 0; i < kJoints; ++i) {
    const float p = reading_->sensors.joint_pos[i];
    if (p < model_.low[i] - kArmMargin || p > model_.high[i] + kArmMargin)
      far += (far.empty() ? "" : ", ") + model_.joint_names[i];
  }
  if (!far.empty()) return "joints read far outside their range: " + far + ". Wrong servo id, direction or zero?";

  try {
    io_.setup();
  } catch (const BusError& e) {
    return e.what();
  }
  Reading fresh;
  if (const BusResult r = io_.read(fresh); !r) return describe(r.fault);
  reading_ = fresh;
  start_ = target_ = fresh.sensors.joint_pos;
  // Hold where it is: no jump when the torque comes on.
  if (const BusResult r = io_.write(start_); !r) return describe(r.fault);
  if (!io_.torque(true)) {
    go_limp(now, "not every servo switched on");
    return why_limp_.data();
  }
  mode_ = Mode::arming;
  armed_at_.reset();
  sit_ = forced_sit_ = fallen_ = stairs_on_ = kicking_ = false;
  bad_power_ = hot_ = 0;
  twist_ = {};
  request_ = {};
  kick_number_ = 0;
  hold_.reset();
  gesture_.reset();
  moving_since_.reset();
  log(now, "armed: moving to the default pose");
  return "";
}

void Controller::go_limp(double now, const char* why) noexcept {
  mode_ = Mode::limp;
  if (why != why_limp_.data()) std::snprintf(why_limp_.data(), why_limp_.size(), "%s", why);
  twist_ = {};
  kicking_ = forced_sit_ = false;
  io_.let_go();  // all at once, unconfirmed
  torque_unconfirmed_ = !io_.torque(false);
  if (torque_unconfirmed_) log(now, "TORQUE OFF NOT CONFIRMED by every servo; trying again when they answer");
  log(now, "limp: %s", why_limp_.data());
}

void Controller::request(double now, const Request& r) noexcept {
  if (!std::ranges::all_of(r.twist, [](float v) { return std::isfinite(v); }) ||
      std::ranges::any_of(r.upper, [](float v) { return std::isinf(v); }))
    return;
  request_ = r;
  request_at_ = now;
}

void Controller::tick(double now) noexcept {
  Reading fresh;
  if (const BusResult result = io_.read(fresh)) {
    reading_ = fresh;
    read_fails_ = 0;
    watch_alerts(now);
  } else {
    ++read_fails_;
    ++total_fails_;
    Text why;
    int n = std::snprintf(why.data(), why.size(), "%s", describe(result.fault));
    for (std::size_t i = 0; i < kJoints; ++i)
      if (result.joints >> i & 1 && n > 0 && static_cast<std::size_t>(n) < why.size())
        n += std::snprintf(why.data() + n, why.size() - static_cast<std::size_t>(n), " %u", model_.servo_ids[i]);
    if (read_fails_ == 1 || read_fails_ % 250 == 0) log(now, "sensor read failed: %s", why.data());
    if (mode_ == Mode::limp) {
      why_limp_ = why;
    } else if (read_fails_ >= kReadFailsMax) {
      Text lost;
      std::snprintf(lost.data(), lost.size(), "lost the sensors: %.130s", why.data());
      go_limp(now, lost.data());
    }
    if (mode_ == Mode::limp || !reading_) return;
  }
  if (now - health_at_ > kHealthSeconds) {
    health_at_ = now;
    watch_power(now);
  }
  switch (mode_) {
    case Mode::limp:
      if (torque_unconfirmed_ && (torque_unconfirmed_ = !io_.torque(false)) == false)
        log(now, "torque off confirmed");
      return;
    case Mode::arming: {
      if (!armed_at_) armed_at_ = now - dt_;
      const double k = std::min(1.0, (now - *armed_at_) / kArmSeconds);
      JointVec target;
      for (std::size_t i = 0; i < kJoints; ++i)
        target[i] = static_cast<float>(start_[i] + (model_.default_pos[i] - start_[i]) * smooth(k));
      send(now, target);
      if (k >= 1 && mode_ == Mode::arming) {
        mode_ = Mode::on;
        main_.reset();
        log(now, "on: the policy is in control");
      }
      return;
    }
    case Mode::on:
      watch_falls(now);
      if (mode_ == Mode::on) act(now);
  }
}

void Controller::watch_alerts(double now) noexcept {
  const std::uint32_t fresh = reading_->alerts & ~alerts_;
  alerts_ = reading_->alerts;
  for (std::size_t i = 0; i < kJoints; ++i)
    if (fresh >> i & 1)
      log(now, "servo %u (%s) reports a hardware error", model_.servo_ids[i], model_.joint_names[i].c_str());
}

void Controller::watch_power(double now) noexcept {
  if (io_.read_health(health_) && mode_ != Mode::limp) (void)io_.write_pwm_cap(health_.volts);  // the read notices a dead line
  const int hottest = std::ranges::max(health_.celsius);
  const bool low = health_.volts < safety_.min_volts;
  bad_power_ = health_.volts > 0 && (low || health_.volts > safety_.max_volts) ? bad_power_ + 1 : 0;
  hot_ = hottest >= safety_.max_celsius ? hot_ + 1 : 0;
  if (mode_ == Mode::limp || std::max(bad_power_, hot_) < kPowerTroubleMax) return;
  Text why;
  if (bad_power_ >= kPowerTroubleMax)
    std::snprintf(why.data(), why.size(), "servo supply %s (%.1f V)", low ? "low" : "high", health_.volts);
  else
    std::snprintf(why.data(), why.size(), "servo hot (%d deg C)", hottest);
  if (mode_ == Mode::on && !sit_ && !fallen_ && model_.can_sit) {
    log(now, "%s: sitting down", why.data());
    forced_sit_ = true;
    set_sit(true, now);
    bad_power_ = hot_ = kPowerTroubleMax - kSitDownChecks;
  } else {
    go_limp(now, why.data());
  }
}

void Controller::watch_falls(double now) noexcept {
  const double up = -static_cast<double>(reading_->sensors.gravity[2]);
  if (!fallen_ && up < kFallCos) {
    fallen_ = true;
    fallen_at_ = now;
    upright_at_.reset();
    log(now, "fell over%s", model_.gets_up ? "; getting up" : "");
    if (!model_.gets_up) go_limp(now, "fell, and this model does not get up");
  } else if (fallen_) {
    if (up <= kUpCos)
      upright_at_.reset();
    else if (!upright_at_)
      upright_at_ = now;
    if (upright_at_ && now - *upright_at_ > kUpSeconds) {
      fallen_ = false;
      log(now, "up again after %.1f s", now - fallen_at_);
    } else if (now - fallen_at_ > kGetUpSeconds) {
      go_limp(now, "could not get up");
    }
  }
}

void Controller::set_sit(bool sit, double now) noexcept {
  if (sit == sit_) return;
  sit_ = sit;
  posture_at_ = now;
}

void Controller::act(double now) noexcept {
  const bool lost = now - request_at_ > safety_.link_timeout_s;
  if (lost) {  // stand still; whether it sits stays as it was
    const bool sit = request_.sit, stairs = request_.stairs;
    request_ = {};
    request_.sit = sit;
    request_.stairs = stairs;
    if (!link_lost_) log(now, "no commands arrive: standing still");
  }
  link_lost_ = lost;
  if (fallen_) {
    // Stay down only if asked again once it is up.
    request_.sit = false;
    sit_ = false;
  } else if (!forced_sit_) {
    set_sit(request_.sit && model_.can_sit, now);
  }
  for (std::size_t i = 0; i < 3; ++i)
    twist_[i] = fallen_ || forced_sit_ ? 0 : std::clamp(request_.twist[i], model_.twist_limits[i].low, model_.twist_limits[i].high);

  const Sensors& sensors = reading_->sensors;
  JointVec offsets;
  bool ok = true;
  kicking_ = run_kick(now, offsets, ok);
  if (!kicking_) {
    const bool stairs = request_.stairs && stairs_ && !fallen_ && !sit_ && twist_[0] > -0.03f;
    if (stairs != stairs_on_) {
      (stairs ? *stairs_ : main_).take_over(stairs ? main_ : *stairs_);
      stairs_on_ = stairs;
    }
    Policy& policy = stairs ? *stairs_ : main_;
    if (policy.model().has_mirror) policy.set_mirrored(pick_side(policy.mirrored(), now));
    ok = policy.step(sensors, {hold_heading(now), sit_}, offsets);
  }
  if (!ok) {
    go_limp(now, "the policy got or gave an invalid number");
    return;
  }
  JointVec target;
  for (std::size_t i = 0; i < kJoints; ++i) target[i] = model_.default_pos[i] + offsets[i];
  blend_gesture(now, target);
  send(now, target);
}

// True while the kick is in charge: first the default pose, then the kick model.
bool Controller::run_kick(double now, JointVec& offsets, bool& ok) noexcept {
  if (!request_.kick || !kick_ || fallen_ || sit_) {
    kick_number_ = 0;
    return false;
  }
  if (kick_number_ != request_.kick) {
    kick_number_ = request_.kick;
    kick_at_ = now;
  }
  const double t = now - kick_at_;
  if (t < kKickHoldSeconds) {
    offsets.fill(0);
    kick_->reset();
    return true;
  }
  if (t >= kKickHoldSeconds + kKickSeconds) return false;
  ok = kick_->step(reading_->sensors, {}, offsets);
  main_.reset();
  return true;
}

float Controller::asked(std::size_t upper_joint) const noexcept {
  const float v = request_.upper[upper_joint];
  return std::isnan(v) ? 0 : v;
}

// Run the walker as its own mirror image? As trained it freezes when told to step left or to walk with its head turned
// right, and slides when it waves its right arm; the other side of each is fine.
bool Controller::pick_side(bool mirrored, double now) const noexcept {
  if (fallen_ || sit_ || now - posture_at_ < kPostureSeconds) return false;
  if (!moving()) {  // standing: the raised arm decides
    const float arm = asked(kRightShoulderPitch) - asked(kLeftShoulderPitch);
    return std::fabs(arm) > 0.1f ? arm > 0 : mirrored;
  }
  if (std::fabs(twist_[1]) > 0.03f && std::fabs(twist_[0]) < 0.05f) return twist_[1] > 0;
  const float yaw = asked(kNeckYaw);
  return std::fabs(yaw) > 0.1f ? yaw < 0 : mirrored;  // nothing one-sided asked for: no needless switching
}

// What the walker is told: the request, plus steering back to the held heading when that asks for no turn.
Vec3 Controller::hold_heading(double now) noexcept {
  const bool plain = request_.hold_heading;
  if (!plain || (twist_[0] == 0 && twist_[1] == 0) || twist_[2] != 0) {
    if (plain && !moving())
      hold_.reset();
    else
      hold_ = Hold{now, {}, 0};
    return twist_;
  }
  const double yaw = reading_->yaw;
  if (!hold_) hold_ = Hold{now, yaw, 0};  // from standing: the way it faces now
  if (!hold_->heading) {                  // straight after a turn
    if (now - hold_->since < kHoldSettleSeconds) return twist_;
    hold_->heading = yaw;
  }
  double error = wrap(*hold_->heading - yaw);
  if (std::fabs(error) > kHoldLetGo) {  // turned by hand: take the new heading
    hold_->heading = yaw;
    error = hold_->sum = 0;
  }
  hold_->sum = std::clamp(hold_->sum + error * dt_, -kHoldSumMax, kHoldSumMax);
  const double turn = std::clamp(kHoldP * error + kHoldI * hold_->sum, -kHoldMax, kHoldMax);
  return {twist_[0], twist_[1], static_cast<float>(turn)};
}

// Gestures: the head and arms slew to the asked pose and back; the policy keeps the legs.
void Controller::blend_gesture(double now, JointVec& target) noexcept {
  if (!moving())
    moving_since_.reset();
  else if (!moving_since_)
    moving_since_ = now;
  const bool active = !std::ranges::all_of(request_.upper, [](float v) { return std::isnan(v); });
  if (!active && !gesture_) return;

  std::array<float, kUpper> goal;
  for (std::size_t i = 0; i < kUpper; ++i) goal[i] = target[upper_at_[i]];
  if (!gesture_) gesture_ = goal;
  const float side = (stairs_on_ ? *stairs_ : main_).mirrored() ? -1.0f : 1.0f;
  for (std::size_t i = 0; i < kUpper; ++i) {
    float v = request_.upper[i];
    if (std::isnan(v)) continue;
    // The trained walker freezes with its head turned right: straight to get going, then at most 17 degrees.
    if (i == kNeckYaw && moving_since_ && side * v < -0.1f)
      v = now - *moving_since_ > kHeadStartSeconds ? side * std::max(side * v, kHeadRightMax) : 0;
    goal[i] = v;
  }
  const auto step = static_cast<float>(kGestureSpeed * dt_);
  float left = 0;
  for (std::size_t i = 0; i < kUpper; ++i) {
    float& at = (*gesture_)[i];
    at += std::clamp(goal[i] - at, -step, step);
    left = std::max(left, std::fabs(at - goal[i]));
    target[upper_at_[i]] = at;
  }
  if (!active && left < 1e-3f) gesture_.reset();
}

void Controller::send(double now, const JointVec& target) noexcept {
  for (std::size_t i = 0; i < kJoints; ++i) {
    float low = model_.low[i], high = model_.high[i];
    if (mode_ == Mode::arming) {  // a joint resting a little outside its range is eased back, not snapped
      low = std::min(low, start_[i]);
      high = std::max(high, start_[i]);
    }
    if (safety_.ease_end_stops && mode_ == Mode::on && read_fails_ == 0) {  // needs to know where the joint is now
      const float at = reading_->sensors.joint_pos[i];
      if (at > low) low = std::min(low, std::max(at - kEase * (at - low), -kFarthestTarget));
      if (at < high) high = std::max(high, std::min(at + kEase * (high - at), kFarthestTarget));
    }
    target_[i] = std::clamp(target[i], low, high);
  }
  if (const BusResult r = io_.write(target_); !r) go_limp(now, describe(r.fault));
}

}  // namespace soccat
