// soccat-bus: look at the servo bus without changing anything on it. It only ever sends read requests.
//
//   soccat-bus scan PORT                     list the servos and the IMU that answer
//   soccat-bus watch PORT SECONDS [ID...]    read them 50 times a second, as the control loop will, and time it
#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <exception>
#include <numeric>
#include <string>
#include <string_view>
#include <vector>

#include "body.hpp"

using namespace soccat;
using namespace std::chrono_literals;

namespace {

constexpr auto kStep = 20ms;
constexpr double kMaxLateMs = 2.0;
constexpr int kMotionAddress = 124, kMotionBytes = 12;

std::vector<std::uint8_t> robot_ids() {
  std::vector<std::uint8_t> ids(kJoints);
  std::iota(ids.begin(), ids.end(), std::uint8_t{1});
  ids.insert(ids.begin(), kImuId);
  return ids;
}

double ms(Clock::duration d) { return std::chrono::duration<double, std::milli>(d).count(); }

int scan(const char* port) {
  Bus bus(port);
  std::size_t found = 0;
  const auto ids = robot_ids();
  for (std::uint8_t id : ids) {
    std::array<std::uint8_t, kMotionBytes> sample;
    const bool imu = id == kImuId;
    const bool answers = imu ? bus.sync_read({&id, 1}, kMotionAddress, kMotionBytes, sample, 20ms).value_or(0) != 0
                             : bus.get(id, 0, 2, 2).has_value();
    std::printf("%3d %-5s %s\n", id, imu ? "IMU" : "servo", answers ? "ok" : "no answer");
    found += answers;
  }
  std::printf("%zu of %zu answer\n", found, ids.size());
  return found == ids.size() ? 0 : 1;
}

void sleep_until(Clock::time_point t) {
  const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count();
  const timespec at{static_cast<time_t>(ns / 1'000'000'000), static_cast<long>(ns % 1'000'000'000)};
  while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &at, nullptr) == EINTR) {
  }
}

int watch(const char* port, double seconds, std::vector<std::uint8_t> ids) {
  Bus bus(port);
  const auto steps = static_cast<std::size_t>(seconds * 50);
  std::vector<std::uint8_t> raw(ids.size() * kMotionBytes);
  std::vector<double> read_ms, late_ms;
  read_ms.reserve(steps);
  late_ms.reserve(steps);
  std::vector<std::size_t> silent(ids.size());
  std::size_t failed = 0, run = 0, longest_run = 0;
  const std::uint32_t all = static_cast<std::uint32_t>((std::uint64_t{1} << ids.size()) - 1);

  auto next = Clock::now();
  for (std::size_t n = 0; n < steps; ++n) {
    next += kStep;
    sleep_until(next);
    const auto start = Clock::now();
    const auto got = bus.sync_read(ids, kMotionAddress, kMotionBytes, raw, 12ms);
    if (!got) throw BusError("the serial line is gone or stuck");
    late_ms.push_back(ms(start - next));
    read_ms.push_back(ms(Clock::now() - start));
    run = *got == all ? 0 : run + 1;
    failed += run > 0;
    longest_run = std::max(longest_run, run);
    for (std::size_t k = 0; k < ids.size(); ++k) silent[k] += !(*got >> k & 1);
  }

  const auto late = std::ranges::count_if(late_ms, [](double l) { return l > kMaxLateMs; });
  std::ranges::sort(read_ms);
  const bool ok = late == 0 && longest_run < 2;
  std::printf("%zu steps, %zu failed reads, longest run of failures %zu\n", steps, failed, longest_run);
  for (std::size_t k = 0; k < ids.size(); ++k)
    if (silent[k]) std::printf("  ID %d was silent %zu times\n", ids[k], silent[k]);
  std::printf("read time: median %.2f ms, 99th percentile %.2f ms, slowest %.2f ms\n", read_ms[steps / 2],
              read_ms[steps * 99 / 100], read_ms.back());
  std::printf("started late: worst %.2f ms, %td steps over %.0f ms\n", std::ranges::max(late_ms), late, kMaxLateMs);
  std::puts(ok ? "ok" : "FAIL");
  return ok ? 0 : 1;
}

// A whole number from 1 to `max`, or 0.
long number(const char* text, long max) {
  char* end;
  const long v = std::strtol(text, &end, 10);
  return *text && !*end && v >= 1 && v <= max ? v : 0;
}

}  // namespace

int main(int argc, char** argv) try {
  const std::string_view verb = argc > 1 ? argv[1] : "";
  if (verb == "scan" && argc == 3) return scan(argv[2]);
  if (verb == "watch" && argc >= 4 && argc <= 4 + static_cast<int>(kJoints) + 1) {
    const long seconds = number(argv[3], 86'400);
    std::vector<std::uint8_t> ids;
    for (int i = 4; i < argc; ++i) ids.push_back(static_cast<std::uint8_t>(number(argv[i], 252)));
    if (seconds && std::ranges::find(ids, 0) == ids.end())
      return watch(argv[2], static_cast<double>(seconds), ids.empty() ? robot_ids() : ids);
  }
  std::fputs("usage: soccat-bus scan PORT\n       soccat-bus watch PORT SECONDS [ID...]\n", stderr);
  return 2;
} catch (const std::exception& e) {
  std::fprintf(stderr, "soccat-bus: %s\n", e.what());
  return 1;
}
