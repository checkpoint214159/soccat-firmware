#pragma once

#include <map>
#include <stdexcept>
#include <string>

#include "controller.hpp"

namespace soccat {

struct ConfigError : std::runtime_error {
  using std::runtime_error::runtime_error;
};

// What belongs to one physical robot. python/soccat_onboard.py writes the file from the robot.yaml that `calibrate`
// makes: one setting a line, its name first.
struct RobotConfig {
  std::string port;
  std::optional<int> p_gain;  // empty: the gain the policy was trained with
  int d_gain = 0;
  double max_amps = 0, max_watts = 0;  // of each motor at stall; 0: no limit
  double gyro_degrees_per_count = 0;
  Mat3 imu_mount{};
  Safety safety;
  struct Servo {
    double direction, zero_offset;
  };
  std::map<std::uint32_t, Servo> servos;  // by servo ID

  // Throws ConfigError if a servo of the model is missing.
  Calibration calibration_for(const Model& model) const;
};

RobotConfig load_robot_config(const std::string& path);  // throws ConfigError

}  // namespace soccat
