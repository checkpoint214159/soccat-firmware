#include "body.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace soccat {
namespace {

using namespace std::chrono_literals;

struct Register {
  std::uint16_t address, size;
};
// XL330-M288-T control table, ROBOTIS e-Manual.
constexpr Register kReturnDelay{9, 1}, kOperatingMode{11, 1}, kShutdown{63, 1}, kTorqueEnable{64, 1}, kGainD{80, 2},
    kGainI{82, 2}, kGainP{84, 2}, kGoalPwm{100, 2}, kGoalPosition{116, 4}, kVoltage{144, 3};
// Present PWM, current, velocity and position, 12 bytes; the IMU board keeps its sample at the same place.
constexpr Register kMotion{124, 12};
static_assert(kMotion.size == ImuDecoder::kBytes);

constexpr std::uint32_t kPositionMode = 3;
constexpr std::uint32_t kShutdownBits = 52;  // overload, electrical shock, overheating; not the voltage of a full pack
constexpr int kPwmMax = 885;

constexpr double kTick = 2 * std::numbers::pi / 4096;
constexpr double kVelocityUnit = 0.229 * 2 * std::numbers::pi / 60;
constexpr int kCentre = 2048, kMaxTick = 4095;
constexpr std::uint8_t kBroadcast = 0xFE, kSyncWrite = 0x83;
constexpr std::uint32_t kAllJoints = (1u << kJoints) - 1;

std::int32_t i32_at(std::span<const std::uint8_t> b) noexcept {
  return static_cast<std::int32_t>(b[0] | b[1] << 8 | b[2] << 16 | static_cast<std::uint32_t>(b[3]) << 24);
}

}  // namespace

int goal_pwm_for(double pack_volts, double max_amps, double max_watts) noexcept {
  double pwm = kPwmMax;
  if (pack_volts > kMotorMaxVolts) pwm = kPwmMax * kMotorMaxVolts / pack_volts;
  if (max_amps > 0 && pack_volts > 0) pwm = std::min(pwm, kPwmMax * std::sqrt(max_amps * kMotorOhms / pack_volts));
  if (max_watts > 0 && pack_volts > 0) pwm = std::min(pwm, kPwmMax * std::sqrt(max_watts * kMotorOhms) / pack_volts);
  return static_cast<int>(std::nearbyint(pwm));
}

const char* describe(BusFault fault) noexcept {
  switch (fault) {
    case BusFault::none: return "ok";
    case BusFault::line_gone: return "the serial line is gone or stuck";
    case BusFault::servo_silent: return "a servo does not answer";
    case BusFault::imu_silent: return "the IMU does not answer";
    case BusFault::imu_no_orientation: return "the IMU has no orientation yet";
    case BusFault::imu_frozen: return "the IMU keeps sending the same sample";
    case BusFault::bad_target: return "a joint target is not a finite number";
  }
  return "unknown";
}

Body::Body(const std::string& port, const std::array<std::uint32_t, kJoints>& servo_ids,
           const Calibration& calibration, const ServoSettings& settings)
    : bus_(port),
      calibration_(calibration),
      settings_(settings),
      imu_(calibration.imu_mount, calibration.gyro_degrees_per_count) {
  ids_[0] = kImuId;
  for (std::size_t i = 0; i < kJoints; ++i) {
    if (servo_ids[i] >= kImuId) throw BusError("servo ID " + std::to_string(servo_ids[i]) + " is out of range");
    ids_[i + 1] = static_cast<std::uint8_t>(servo_ids[i]);
  }
}

Body::~Body() {
  if (torque_on_) let_go();
  for (int tries = 3; torque_on_ && tries > 0; --tries) (void)torque(false);
}

void Body::setup() {
  const auto put = [this](std::uint8_t id, Register r, int value) {
    const PutResult result = bus_.put(id, r.address, static_cast<std::uint32_t>(value), r.size);
    if (result != PutResult::ok)
      throw BusError("servo " + std::to_string(id) +
                     (result == PutResult::refused ? " refuses" : " does not answer") + " a write to register " +
                     std::to_string(r.address));
  };
  for (std::uint8_t id : servo_ids()) {
    // Permanent settings: write them only where they differ.
    for (const auto& [r, want] : {std::pair{kReturnDelay, 0u}, {kOperatingMode, kPositionMode}, {kShutdown, kShutdownBits}}) {
      const auto now = bus_.get(id, r.address, r.size);
      if (!now) throw BusError("servo " + std::to_string(id) + " does not answer");
      if (*now != want) put(id, r, static_cast<int>(want));
    }
    put(id, kGainD, settings_.d_gain);
    put(id, kGainI, 0);
    put(id, kGainP, settings_.p_gain);
  }

  Health health{};
  BusResult result;
  for (int tries = 3; tries > 0; --tries)
    if ((result = read_health(health))) break;
  if (!result || !(health.volts > 0)) throw BusError("cannot read the servos' supply voltage, which the motor limits need");
  for (std::uint8_t id : servo_ids()) put(id, kGoalPwm, goal_pwm_for(health.volts, settings_.max_amps, settings_.max_watts));
}

BusResult Body::torque(bool on) noexcept {
  if (on) torque_on_ = true;  // from here on, assume some servo holds
  std::uint32_t silent = 0;
  for (std::size_t i = 0; i < kJoints; ++i)
    if (bus_.put(servo_ids()[i], kTorqueEnable.address, on, kTorqueEnable.size) != PutResult::ok) silent |= 1u << i;
  if (silent) return {BusFault::servo_silent, silent};
  torque_on_ = on;
  return {};
}

void Body::let_go() noexcept {
  Packet p(kBroadcast, kSyncWrite);
  p.u16(kTorqueEnable.address).u16(kTorqueEnable.size);
  for (std::uint8_t id : servo_ids()) p.u8(id).u8(0);
  (void)bus_.send(p.finish());
}

BusResult Body::read(Reading& out) noexcept {
  std::array<std::uint8_t, kDevices * kMotion.size> raw;
  const auto got = bus_.sync_read(ids_, kMotion.address, kMotion.size, raw, 12ms);
  if (!got) return {BusFault::line_gone};
  if (const std::uint32_t silent = ~(*got >> 1) & kAllJoints) return {BusFault::servo_silent, silent};
  if (!(*got & 1)) return {BusFault::imu_silent};

  Reading r;
  const std::span<const std::uint8_t> bytes(raw);
  switch (imu_.decode(bytes.first<kMotion.size>(), r.sensors.gyro, r.sensors.gravity, r.yaw)) {
    case ImuStatus::ok: break;
    case ImuStatus::no_orientation: return {BusFault::imu_no_orientation};
    case ImuStatus::frozen: return {BusFault::imu_frozen};
  }
  for (std::size_t i = 0; i < kJoints; ++i) {
    const auto servo = bytes.subspan((i + 1) * kMotion.size, kMotion.size);
    const double sign = calibration_.direction[i];
    r.sensors.joint_vel[i] = static_cast<float>(sign * (i32_at(servo.subspan(4)) * kVelocityUnit));
    r.sensors.joint_pos[i] = static_cast<float>(
        sign * (static_cast<double>(i32_at(servo.subspan(8))) - kCentre) * kTick - calibration_.zero_offset[i]);
  }
  r.alerts = bus_.alerts() >> 1;
  out = r;
  return {};
}

BusResult Body::write(const JointVec& targets) noexcept {
  Packet p(kBroadcast, kSyncWrite);
  p.u16(kGoalPosition.address).u16(kGoalPosition.size);
  for (std::size_t i = 0; i < kJoints; ++i) {
    if (!std::isfinite(targets[i])) return {BusFault::bad_target};
    const double tick =
        std::nearbyint(calibration_.direction[i] * (targets[i] + calibration_.zero_offset[i]) / kTick + kCentre);
    p.u8(servo_ids()[i]).u32(static_cast<std::uint32_t>(std::clamp(tick, 0.0, double{kMaxTick})));
  }
  return bus_.send(p.finish()) ? BusResult{} : BusResult{BusFault::line_gone};
}

BusResult Body::read_health(Health& out) noexcept {
  std::array<std::uint8_t, kJoints * kVoltage.size> raw;
  const auto got = bus_.sync_read(servo_ids(), kVoltage.address, kVoltage.size, raw, 12ms);
  if (!got) return {BusFault::line_gone};
  if (*got != kAllJoints) return {BusFault::servo_silent, ~*got & kAllJoints};
  int tenths = 0;
  for (std::size_t i = 0; i < kJoints; ++i) {
    tenths += raw[3 * i] | raw[3 * i + 1] << 8;
    out.celsius[i] = raw[3 * i + 2];
  }
  out.volts = static_cast<double>(tenths) / kJoints / 10;
  return {};
}

BusResult Body::write_pwm_cap(double pack_volts) noexcept {
  Packet p(kBroadcast, kSyncWrite);
  p.u16(kGoalPwm.address).u16(kGoalPwm.size);
  const int cap = goal_pwm_for(pack_volts, settings_.max_amps, settings_.max_watts);
  for (std::uint8_t id : servo_ids()) p.u8(id).u16(static_cast<std::uint16_t>(cap));
  return bus_.send(p.finish()) ? BusResult{} : BusResult{BusFault::line_gone};
}

}  // namespace soccat
