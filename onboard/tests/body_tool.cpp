// Test helper: carries out driver calls read from stdin, one per line, and prints what they returned.
// The first line is the calibration: P gain, D gain and current limit, then id, direction and zero offset per joint, then the IMU mount.
#include <cstdio>
#include <exception>
#include <iostream>
#include <string>

#include "body.hpp"

using namespace soccat;

namespace {

void print(const char* what, BusResult r) { std::printf("%s %s %x", what, r ? "ok" : "failed", r.joints); }

template <class T>
void print(const T& values) {
  for (auto v : values) std::printf(" %.9g", static_cast<double>(v));
}

}  // namespace

int main(int argc, char** argv) try {
  if (argc != 2) return 2;
  ServoSettings settings;
  Calibration c;
  std::array<std::uint32_t, kJoints> ids;
  std::cin >> settings.p_gain >> settings.d_gain >> settings.max_amps >> settings.max_watts;
  for (std::size_t i = 0; i < kJoints; ++i) std::cin >> ids[i] >> c.direction[i] >> c.zero_offset[i];
  for (auto& row : c.imu_mount)
    for (double& v : row) std::cin >> v;
  Body body(argv[1], ids, c, settings);

  for (std::string call; std::cin >> call;) {
    if (call == "setup") {
      try {
        body.setup();
        std::printf("setup ok");
      } catch (const BusError& e) {
        std::printf("setup failed: %s", e.what());
      }
    } else if (call == "on" || call == "off") {
      print("torque", body.torque(call == "on"));
    } else if (call == "read") {
      Reading r;
      const BusResult result = body.read(r);
      print("read", result);
      if (result) {
        print(r.sensors.joint_pos), print(r.sensors.joint_vel), print(r.sensors.gyro), print(r.sensors.gravity);
        std::printf(" %.17g %x", r.yaw, r.alerts);
      } else {
        std::printf(" %s", describe(result.fault));
      }
    } else if (call == "write") {
      JointVec targets;
      for (float& t : targets) {
        std::string text;
        std::cin >> text;
        t = std::stof(text);  // also takes nan
      }
      print("write", body.write(targets));
    } else if (call == "health") {
      Health h{};
      const BusResult result = body.read_health(h);
      print("health", result);
      if (result) std::printf(" %.9g", h.volts), print(h.celsius);
    } else if (call == "cap") {
      double volts;
      std::cin >> volts;
      print("cap", body.write_pwm_cap(volts));
    } else {
      return 2;
    }
    std::puts("");
    std::fflush(stdout);
  }
} catch (const std::exception& e) {
  std::printf("error: %s\n", e.what());
  return 1;
}
