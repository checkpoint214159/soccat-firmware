// soccat-policy: check policy files on the machine that will run them.
//
//   soccat-policy check FILE...     replay the recorded answers, then time 20,000 steps
//   soccat-policy replay FILE       steps on stdin, joint offsets on stdout, both raw float32 (for the tests)
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <exception>
#include <string_view>
#include <vector>

#include "network.hpp"
#include "policy.hpp"

using namespace soccat;

namespace {

constexpr float kMaxError = 1e-4f;    // rad
constexpr double kMaxP99Us = 1000.0;  // 1 ms of the 20 ms step
constexpr int kTimedSteps = 20'000;

bool check(const char* path) {
  const Model model = load_model(path);
  float error = 0;
  for (std::size_t n = 0; n < model.check_inputs.size(); ++n) {
    JointVec y;
    run_network(model, model.check_inputs[n], y);
    for (std::size_t i = 0; i < kJoints; ++i) {
      const float e = std::fabs(y[i] - model.check_outputs[n][i]);
      if (!(e <= error)) error = e;  // a NaN sticks
    }
  }

  Policy policy(model);
  Sensors sensors{{}, {0, 0, -1}, model.default_pos, {}};
  JointVec offsets{};
  std::vector<double> us(kTimedSteps);
  bool finite = true;
  for (double& t : us) {
    const auto start = std::chrono::steady_clock::now();
    finite &= policy.step(sensors, {{0.15f, 0, 0}, false}, offsets);
    t = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - start).count();
  }
  std::ranges::sort(us);
  const double p99 = us[us.size() * 99 / 100];

  const bool same = error <= kMaxError && finite, fast = p99 < kMaxP99Us;
  std::printf("%s\n  answers  %s  largest difference %.7f rad over %zu recorded inputs (limit %.4f)\n", path,
              same ? "ok  " : "FAIL", static_cast<double>(error), model.check_inputs.size(),
              static_cast<double>(kMaxError));
  std::printf("  speed    %s  median %.0f us, 99th percentile %.0f us, slowest %.0f us (99th limit %.0f)\n",
              fast ? "ok  " : "FAIL", us[us.size() / 2], p99, us.back(), kMaxP99Us);
  return same && fast;
}

// One replayed step on stdin.
struct Record {
  Sensors sensors;
  Vec3 twist;
  float sit, mirrored, reset;
};
static_assert(sizeof(Record) == (3 + 3 + 16 + 16 + 3 + 3) * sizeof(float));

bool replay(const char* path) {
  const Model model = load_model(path);
  Policy policy(model);
  Record r;
  while (std::fread(&r, sizeof r, 1, stdin) == 1) {
    if (r.reset != 0) policy.reset();
    policy.set_mirrored(r.mirrored != 0);
    JointVec offsets;
    if (!policy.step(r.sensors, {r.twist, r.sit != 0}, offsets)) offsets.fill(NAN);
    if (std::fwrite(offsets.data(), sizeof offsets, 1, stdout) != 1) return false;
  }
  return std::fflush(stdout) == 0;
}

}  // namespace

int main(int argc, char** argv) try {
  const std::string_view verb = argc > 1 ? argv[1] : "";
  if (verb == "check" && argc > 2) {
    bool ok = true;
    for (int i = 2; i < argc; ++i) ok &= check(argv[i]);
    return ok ? 0 : 1;
  }
  if (verb == "replay" && argc == 3) return replay(argv[2]) ? 0 : 1;
  std::fputs("usage: soccat-policy check FILE...\n       soccat-policy replay FILE\n", stderr);
  return 2;
} catch (const std::exception& e) {
  std::fprintf(stderr, "soccat-policy: %s\n", e.what());
  return 1;
}
