// The 16 XL330 servos and the IMU board, as joint angles in policy order.
#pragma once

#include <string>

#include "dynamixel.hpp"
#include "imu.hpp"
#include "policy.hpp"

namespace soccat {

inline constexpr std::uint8_t kImuId = 200;
inline constexpr double kMotorMaxVolts = 6.0;       // the XL330's rating
inline constexpr double kMotorOhms = 5.0 / 1.47;    // from its stall current at 5 V, ROBOTIS e-Manual

// Goal PWM that keeps the motor at about 6 V on a fuller battery. Same rule as goal_pwm_for in
// soccat_firmware/xl330.py.
//
// `max_amps` also limits the supply current of a stalled motor; 0: no limit. In position mode the factory firmware
// ignores Current Limit and Goal Current, so Goal PWM has to do it. At a duty d a stalled motor draws d * d * volts / R
// from the supply. A motor that is being turned backwards by its load can draw more.
//
// `max_watts` limits the same thing as a power, so the motors stay equally strong as the battery drains; 0: no limit.
int goal_pwm_for(double pack_volts, double max_amps = 0, double max_watts = 0) noexcept;

// What belongs to one physical robot.
struct Calibration {
  std::array<double, kJoints> direction;    // 1 or -1
  std::array<double, kJoints> zero_offset;  // rad
  Mat3 imu_mount;                           // rows: trunk x, y, z in the sensor's axes
  double gyro_degrees_per_count = 0.0175;
};

struct ServoSettings {
  int p_gain, d_gain;
  double max_amps = 0, max_watts = 0;  // of each motor at stall; 0: no limit
};

enum class BusFault { none, line_gone, servo_silent, imu_silent, imu_no_orientation, imu_frozen, bad_target };
const char* describe(BusFault fault) noexcept;

struct BusResult {
  BusFault fault = BusFault::none;
  std::uint32_t joints = 0;  // servo_silent: a bit per silent joint
  explicit operator bool() const noexcept { return fault == BusFault::none; }
};

struct Reading {
  Sensors sensors;
  double yaw;             // heading, rad, from an arbitrary start
  std::uint32_t alerts;   // a bit per joint whose servo reports a hardware error
};

struct Health {
  double volts;  // average over the servos
  std::array<int, kJoints> celsius;
};

class Body {
 public:
  // Opens the line and moves nothing. Throws BusError.
  Body(const std::string& port, const std::array<std::uint32_t, kJoints>& servo_ids, const Calibration& calibration,
       const ServoSettings& settings);
  // Lets go of the motors if this object switched them on.
  ~Body();
  Body(const Body&) = delete;
  Body& operator=(const Body&) = delete;

  // Settings the loop depends on, and the Goal PWM cap. Run it with torque off, before every torque(true): the servos
  // refuse the permanent settings otherwise, and forget the others at power-off. Throws BusError.
  void setup();

  // Tells every servo, whatever the others answer. A failure names the joints that did not confirm.
  [[nodiscard]] BusResult torque(bool on) noexcept;

  // One message that switches every motor off at once. Nothing confirms it: call torque(false) after it.
  void let_go() noexcept;

  // The loop's calls. None of them allocates, throws or retries; `read` takes 12 ms at most.
  [[nodiscard]] BusResult read(Reading& out) noexcept;
  [[nodiscard]] BusResult write(const JointVec& targets) noexcept;  // rad

  // About once a second: voltage and temperatures, and the cap that follows from the voltage.
  [[nodiscard]] BusResult read_health(Health& out) noexcept;
  [[nodiscard]] BusResult write_pwm_cap(double pack_volts) noexcept;

 private:
  static constexpr std::size_t kDevices = kJoints + 1;  // the IMU first, then the joints

  Bus bus_;
  std::array<std::uint8_t, kDevices> ids_;
  Calibration calibration_;
  ServoSettings settings_;
  ImuDecoder imu_;
  bool torque_on_ = false;

  std::span<const std::uint8_t> servo_ids() const noexcept { return std::span(ids_).subspan(1); }
};

}  // namespace soccat
