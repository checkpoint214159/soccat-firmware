// Test helper: steps the controller against a made-up robot and a made-up clock.
// Reads one StepIn after another from stdin and answers each with a StepOut. tests/test_controller.py has the layouts.
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <exception>
#include <filesystem>

#include "controller.hpp"

using namespace soccat;

namespace {

struct StepIn {
  double now, yaw;
  float pos[kJoints], vel[kJoints], gyro[3], gravity[3];
  float volts, celsius;
  float twist[3], upper[kUpper];
  std::uint8_t sit, stairs, kick, hold_heading;
  std::uint8_t has_request, arm, disarm, read_fails, write_fails, torque_fails, calibrated, ease;
};
static_assert(sizeof(StepIn) == 224);

struct StepOut {
  float target[kJoints];
  std::uint32_t writes, pwm_caps;  // so far
  std::uint8_t mode, driving, fallen, sitting, torque, pad[3];
  char text[160];     // why it is limp, or why arm() was refused
  char events[400];  // since the last step, one a line
};
static_assert(sizeof(StepOut) == 640);

struct FakeIo final : RobotIo {
  StepIn in{};
  StepOut out{};
  void setup() override {}
  BusResult torque(bool on) noexcept override {
    if (in.torque_fails) return {BusFault::servo_silent, 1};
    out.torque = on;
    return {};
  }
  void let_go() noexcept override {
    if (!in.torque_fails) out.torque = 0;
  }
  BusResult read(Reading& r) noexcept override {
    if (in.read_fails) return {BusFault::servo_silent, 1u << 4};
    std::ranges::copy(in.pos, r.sensors.joint_pos.begin());
    std::ranges::copy(in.vel, r.sensors.joint_vel.begin());
    std::ranges::copy(in.gyro, r.sensors.gyro.begin());
    std::ranges::copy(in.gravity, r.sensors.gravity.begin());
    r.yaw = in.yaw;
    r.alerts = 0;
    return {};
  }
  BusResult write(const JointVec& t) noexcept override {
    if (in.write_fails) return {BusFault::line_gone};
    std::ranges::copy(t, out.target);
    ++out.writes;
    return {};
  }
  BusResult read_health(Health& h) noexcept override {
    if (in.read_fails) return {BusFault::servo_silent, 1u << 4};
    h.volts = static_cast<double>(in.volts);
    h.celsius.fill(static_cast<int>(in.celsius));
    return {};
  }
  BusResult write_pwm_cap(double) noexcept override {
    ++out.pwm_caps;
    return {};
  }
};

struct Events final : EventLog {
  std::string text;
  void event(double, const char* t) noexcept override { text.append(t).append("\n"); }
};

}  // namespace

int main(int argc, char** argv) try {
  if (argc != 2) return 2;
  const std::filesystem::path folder = argv[1];
  const Model main_model = load_model(folder / "main.scpol");
  std::optional<Model> stairs, kick;
  if (std::filesystem::exists(folder / "stairs.scpol")) stairs = load_model(folder / "stairs.scpol");
  if (std::filesystem::exists(folder / "kick.scpol")) kick = load_model(folder / "kick.scpol");

  FakeIo io;
  Events events;
  std::optional<Controller> c;
  while (std::fread(&io.in, sizeof io.in, 1, stdin) == 1) {
    const StepIn& in = io.in;
    if (!c) {
      Safety safety;
      safety.calibrated = in.calibrated;
      safety.ease_end_stops = in.ease;
      c.emplace(io, PolicySet{&main_model, stairs ? &*stairs : nullptr, kick ? &*kick : nullptr}, safety, events, in.now);
    }
    std::string refusal;
    if (in.has_request) {
      Request r;
      std::ranges::copy(in.twist, r.twist.begin());
      std::ranges::copy(in.upper, r.upper.begin());
      r.sit = in.sit, r.stairs = in.stairs, r.kick = in.kick, r.hold_heading = in.hold_heading;
      c->request(in.now, r);
    }
    if (in.arm) refusal = c->arm(in.now);
    if (in.disarm) c->disarm(in.now, "asked to");
    if (!in.arm) c->tick(in.now);
    StepOut& out = io.out;
    out.mode = static_cast<std::uint8_t>(c->mode());
    out.driving = static_cast<std::uint8_t>(c->driving());
    out.fallen = c->fallen();
    out.sitting = c->sitting();
    std::snprintf(out.text, sizeof out.text, "%s", refusal.empty() ? c->why_limp() : refusal.c_str());
    std::snprintf(out.events, sizeof out.events, "%s", events.text.c_str());
    events.text.clear();
    if (std::fwrite(&out, sizeof out, 1, stdout) != 1 || std::fflush(stdout) != 0) return 1;
  }
  return 0;
} catch (const std::exception& e) {
  std::fprintf(stderr, "%s\n", e.what());
  return 1;
}
