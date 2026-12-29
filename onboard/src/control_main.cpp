// soccat-control: the program that moves the robot.
//
//   soccat-control CONFIG POLICY_FOLDER SOCKET
//
// CONFIG is written by python/soccat_onboard.py from robot.yaml. POLICY_FOLDER holds main.scpol and, if wanted,
// stairs.scpol and kick.scpol. The motors stay off until a client on SOCKET asks for them, and go off when it ends.
#include <poll.h>
#include <sys/mman.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <exception>
#include <filesystem>

#include "link.hpp"
#include "network.hpp"
#include "robot_config.hpp"

using namespace soccat;

namespace {

volatile std::sig_atomic_t g_stop = 0;

double seconds(Clock::time_point t) { return std::chrono::duration<double>(t.time_since_epoch()).count(); }

void sleep_until(Clock::time_point t) {
  const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count();
  const timespec at{static_cast<time_t>(ns / 1'000'000'000), static_cast<long>(ns % 1'000'000'000)};
  while (!g_stop && clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &at, nullptr) == EINTR) {
  }
}

template <std::size_t N>
void copy_text(char (&to)[N], const char* from) {
  std::snprintf(to, N, "%s", from);
}

// To the client and to standard output, but never waiting for either.
class Events final : public EventLog {
 public:
  explicit Events(double start) : start_(start) {}
  void set_link(Link* link) { link_ = link; }

  void event(double now, const char* text) noexcept override {
    if (link_) {
      EventMessage m;
      copy_text(m.text, text);
      link_->send(m);
    }
    char line[200];
    const int n = std::snprintf(line, sizeof line, "[%8.1f] %s\n", now - start_, text);
    pollfd out{STDOUT_FILENO, POLLOUT, 0};
    if (n > 0 && poll(&out, 1, 0) == 1 && out.revents & POLLOUT)
      [[maybe_unused]] const ssize_t ignored = write(STDOUT_FILENO, line, std::min<std::size_t>(static_cast<std::size_t>(n), sizeof line - 1));
  }

 private:
  double start_;
  Link* link_ = nullptr;
};

std::optional<Model> load(const std::filesystem::path& file, bool required) {
  if (!required && !std::filesystem::exists(file)) return {};
  Model m = load_model(file);
  if (!(largest_error(m) <= kMaxError)) throw ModelError(file.string() + ": this computer gets other answers than the laptop did");
  return m;
}

StateMessage describe_state(const Controller& c) {
  StateMessage s{};
  s.type = MessageType::state;
  if (const auto& r = c.reading()) {
    s.has_sensors = 1;
    s.yaw = r->yaw;
    s.alerts = r->alerts;
    std::ranges::copy(r->sensors.joint_pos, s.joint_pos);
    std::ranges::copy(r->sensors.joint_vel, s.joint_vel);
    std::ranges::copy(r->sensors.gyro, s.gyro);
    std::ranges::copy(r->sensors.gravity, s.gravity);
  }
  std::ranges::copy(c.target(), s.target);
  std::ranges::copy(c.twist(), s.twist);
  s.volts = static_cast<float>(c.health().volts);
  std::ranges::transform(c.health().celsius, s.celsius, [](int t) { return static_cast<std::uint8_t>(t); });
  s.failed_reads = c.failed_reads();
  s.mode = c.mode();
  s.driving = c.driving();
  s.fallen = c.fallen();
  s.sitting = c.sitting();
  s.power_trouble = c.power_trouble();
  copy_text(s.why_limp, c.why_limp());
  return s;
}

Request request_from(const CommandMessage& m) {
  Request r;
  std::ranges::copy(m.twist, r.twist.begin());
  std::ranges::copy(m.upper, r.upper.begin());
  r.sit = m.sit;
  r.stairs = m.stairs;
  r.hold_heading = m.hold_heading;
  r.kick = m.kick;
  return r;
}

void run(const char* config_file, const std::filesystem::path& policies, const char* socket) {
  const RobotConfig config = load_robot_config(config_file);
  const auto main_model = load(policies / "main.scpol", true);
  const auto stairs_model = load(policies / "stairs.scpol", false);
  const auto kick_model = load(policies / "kick.scpol", false);

  Events events(seconds(Clock::now()));
  HelloMessage hello{};
  hello.type = MessageType::hello;
  hello.protocol = kProtocol;
  hello.calibrated = config.safety.calibrated;
  hello.policies = 1u | (stairs_model ? 2u : 0u) | (kick_model ? 4u : 0u);
  std::ranges::copy(main_model->source_sha256, hello.main_sha256);

  const ServoSettings settings{config.p_gain.value_or(static_cast<int>(main_model->p_gain + 0.5f)), config.d_gain,
                               config.max_amps, config.max_watts};
  Body body(config.port, main_model->servo_ids, config.calibration_for(*main_model), settings);
  Link link(socket, hello);
  events.set_link(&link);
  BodyIo io(body);
  Controller controller(io, {&*main_model, stairs_model ? &*stairs_model : nullptr, kick_model ? &*kick_model : nullptr},
                        config.safety, events, seconds(Clock::now()));
  controller.disarm(seconds(Clock::now()), "just started");  // a restart after a crash must not leave it stiff

  (void)mlockall(MCL_CURRENT | MCL_FUTURE);  // no waiting for memory inside the loop, where that is allowed

  const auto step = std::chrono::nanoseconds(1'000'000'000 / main_model->control_hz);
  std::uint32_t tick = 0, late = 0, last_id = 0;
  char refusal[sizeof StateMessage::refusal] = "";
  auto next = Clock::now();
  while (!g_stop) {
    const auto start = Clock::now();
    if (link.accept_client()) {  // it numbers its orders from 1
      last_id = 0;
      refusal[0] = '\0';
    }
    while (const auto m = link.receive()) {
      const double now = seconds(Clock::now());
      controller.request(now, request_from(*m));
      if (m->order == Order::none || m->id == last_id) continue;
      last_id = m->id;
      refusal[0] = '\0';
      if (m->order == Order::arm)
        copy_text(refusal, controller.arm(now).c_str());
      else if (m->order == Order::disarm && controller.mode() != Mode::limp)
        controller.disarm(now, "asked to");
    }
    controller.tick(seconds(Clock::now()));

    StateMessage s = describe_state(controller);
    s.tick = ++tick;
    s.late = late;
    s.answered = last_id;
    copy_text(s.refusal, refusal);
    s.work_ms = std::chrono::duration<float, std::milli>(Clock::now() - start).count();
    link.send(s);

    next += step;
    if (const auto end = Clock::now(); next < end) {
      ++late;
      next = end;
    }
    sleep_until(next);
  }
  controller.disarm(seconds(Clock::now()), "shutting down");
}

}  // namespace

int main(int argc, char** argv) try {
  if (argc != 4) {
    std::fputs("usage: soccat-control CONFIG POLICY_FOLDER SOCKET\n", stderr);
    return 2;
  }
  struct sigaction stop{};
  stop.sa_handler = [](int) { g_stop = 1; };
  sigaction(SIGTERM, &stop, nullptr);
  sigaction(SIGINT, &stop, nullptr);
  sigaction(SIGHUP, &stop, nullptr);
  run(argv[1], argv[2], argv[3]);
  return 0;
} catch (const std::exception& e) {
  std::fprintf(stderr, "soccat-control: %s\n", e.what());
  return 1;
}
