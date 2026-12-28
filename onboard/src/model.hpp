// One policy file (.scpol), written by tools/export_policy.py and read once at start.
#pragma once

#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

#include "contract.hpp"

namespace soccat {

struct ModelError : std::runtime_error {
  using std::runtime_error::runtime_error;
};

struct Range {
  float low, high;
};

struct Layer {
  std::size_t inputs, outputs;
  std::vector<float> weights;  // one row per output
  std::vector<float> bias;
};

// Where each value comes from, and its sign, in the left-right mirrored robot.
template <std::size_t N>
struct MirrorTable {
  std::array<std::uint32_t, N> from;
  std::array<float, N> sign;
};

struct Model {
  std::string source_sha256;  // of the ONNX file it was made from

  std::uint32_t control_hz;
  float p_gain;  // XL330 Position P Gain
  std::array<std::string, kJoints> joint_names;
  std::array<std::uint32_t, kJoints> servo_ids;
  JointVec default_pos, low, high;  // rad

  double gait_period_s;
  bool can_sit, gets_up, has_mirror;
  std::array<Range, 3> twist_limits;  // vx, vy (m/s), wz (rad/s)
  MirrorTable<kInputs> mirror_inputs;
  MirrorTable<kJoints> mirror_joints;

  InputVec mean, scale;
  std::array<Layer, kLayers.size() - 1> layers;

  // Inputs recorded on the laptop with the answers ONNX Runtime gave.
  std::vector<InputVec> check_inputs;
  std::vector<JointVec> check_outputs;
};

// Throws ModelError if the file is damaged, cut short or not in this format.
Model load_model(const std::string& path);

}  // namespace soccat
