#include "robot_config.hpp"

#include <cmath>
#include <fstream>
#include <set>
#include <sstream>

namespace soccat {

RobotConfig load_robot_config(const std::string& path) {
  std::ifstream file(path);
  if (!file) throw ConfigError(path + ": cannot open it");
  RobotConfig c;
  std::set<std::string> missing{"port", "calibrated", "d_gain", "gyro_dps", "imu_mount", "min_volts", "max_volts",
                                "max_temp_c", "link_timeout_s"};
  std::string line;
  for (int number = 1; std::getline(file, line); ++number) {
    std::istringstream in(line);
    std::string name;
    if (!(in >> name) || name[0] == '#') continue;
    if (name == "port") {
      in >> c.port;
    } else if (name == "calibrated") {
      in >> c.safety.calibrated;
    } else if (name == "p_gain") {
      int gain;
      if (in >> gain) c.p_gain = gain;
    } else if (name == "d_gain") {
      in >> c.d_gain;
    } else if (name == "max_current_a") {
      if (in >> c.max_amps && !(c.max_amps > 0 && c.max_amps <= 1.75))
        throw ConfigError(path + ": max_current_a must be over 0 and at most 1.75; leave it out for no limit");
    } else if (name == "max_power_w") {
      if (in >> c.max_watts && !(c.max_watts > 0 && c.max_watts <= 11))
        throw ConfigError(path + ": max_power_w must be over 0 and at most 11; leave it out for no limit");
    } else if (name == "ease_end_stops") {
      in >> c.safety.ease_end_stops;
    } else if (name == "gyro_dps") {
      in >> c.gyro_degrees_per_count;
    } else if (name == "imu_mount") {
      for (auto& row : c.imu_mount)
        for (double& v : row) in >> v;
    } else if (name == "min_volts") {
      in >> c.safety.min_volts;
    } else if (name == "max_volts") {
      in >> c.safety.max_volts;
    } else if (name == "max_temp_c") {
      in >> c.safety.max_celsius;
    } else if (name == "link_timeout_s") {
      in >> c.safety.link_timeout_s;
    } else if (name == "servo") {
      std::uint32_t id;
      RobotConfig::Servo s;
      if (in >> id >> s.direction >> s.zero_offset) {
        if (std::fabs(s.direction) != 1) throw ConfigError(path + ": a servo's direction must be 1 or -1");
        c.servos[id] = s;
      }
    } else {
      throw ConfigError(path + ": unknown setting " + name);
    }
    std::string extra;
    if (in.fail() || in >> extra) throw ConfigError(path + ": line " + std::to_string(number) + " is not right");
    missing.erase(name);
  }
  if (!missing.empty()) throw ConfigError(path + ": " + *missing.begin() + " is missing");

  for (std::size_t a = 0; a < 3; ++a)
    for (std::size_t b = 0; b < 3; ++b) {
      double dot = 0;
      for (std::size_t k = 0; k < 3; ++k) dot += c.imu_mount[a][k] * c.imu_mount[b][k];
      if (!(std::fabs(dot - (a == b)) < 0.02)) throw ConfigError(path + ": imu_mount is not a rotation");
    }
  const auto& m = c.imu_mount;
  if (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
          m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]) < 0)
    throw ConfigError(path + ": imu_mount is a mirror image, not a rotation");
  return c;
}

Calibration RobotConfig::calibration_for(const Model& model) const {
  Calibration c;
  c.imu_mount = imu_mount;
  c.gyro_degrees_per_count = gyro_degrees_per_count;
  for (std::size_t i = 0; i < kJoints; ++i) {
    const auto servo = servos.find(model.servo_ids[i]);
    if (servo == servos.end())
      throw ConfigError("the robot's settings have no servo " + std::to_string(model.servo_ids[i]));
    c.direction[i] = servo->second.direction;
    c.zero_offset[i] = servo->second.zero_offset;
  }
  return c;
}

}  // namespace soccat
