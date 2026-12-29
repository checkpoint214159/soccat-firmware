#include "network.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace soccat {
namespace {

constexpr std::size_t kWidest = std::ranges::max(kLayers);

// Sums in separate lanes, which the compiler turns into SIMD without -ffast-math.
float dot(const float* a, const float* b, std::size_t n) noexcept {
  constexpr std::size_t kLanes = 16;
  float lanes[kLanes] = {};
  std::size_t i = 0;
  for (; i + kLanes <= n; i += kLanes)
    for (std::size_t k = 0; k < kLanes; ++k) lanes[k] += a[i + k] * b[i + k];
  float sum = 0;
  for (float lane : lanes) sum += lane;
  for (; i < n; ++i) sum += a[i] * b[i];
  return sum;
}

}  // namespace

void run_network(const Model& model, const InputVec& input, JointVec& output) noexcept {
  std::array<float, kWidest> first, second;
  float *in = first.data(), *out = second.data();
  for (std::size_t i = 0; i < kInputs; ++i) in[i] = (input[i] - model.mean[i]) / model.scale[i];

  for (std::size_t l = 0; l < model.layers.size(); ++l) {
    const Layer& layer = model.layers[l];
    const bool last = l + 1 == model.layers.size();
    for (std::size_t o = 0; o < layer.outputs; ++o) {
      const float sum = layer.bias[o] + dot(&layer.weights[o * layer.inputs], in, layer.inputs);
      out[o] = !last && sum < 0 ? std::expm1(sum) : sum;
    }
    std::swap(in, out);
  }
  std::copy_n(in, kJoints, output.begin());
}

float largest_error(const Model& model) noexcept {
  float error = 0;
  for (std::size_t n = 0; n < model.check_inputs.size(); ++n) {
    JointVec y;
    run_network(model, model.check_inputs[n], y);
    for (std::size_t i = 0; i < kJoints; ++i) {
      const float e = std::fabs(y[i] - model.check_outputs[n][i]);
      if (!(e <= error)) error = e;
      if (std::isnan(e)) return e;
    }
  }
  return error;
}

}  // namespace soccat
