#pragma once

#include "model.hpp"

namespace soccat {

struct Sensors {
  Vec3 gyro;           // rad/s, body frame
  Vec3 gravity;        // unit vector, body frame: (0, 0, -1) when upright
  JointVec joint_pos;  // rad, absolute
  JointVec joint_vel;  // rad/s
};

struct Command {
  Vec3 twist{};  // vx, vy (m/s), wz (rad/s)
  bool sit = false;
};

// Runs one model step by step: builds its 68 inputs and keeps its last action and gait clock.
// The model must outlive it. Nothing here allocates or throws after construction.
class Policy {
 public:
  explicit Policy(const Model& model) noexcept : model_(&model) {}

  void reset() noexcept;

  // Continue mid-stride where `other` left off.
  void take_over(const Policy& other) noexcept;

  // Run the model as its own mirror image, for one that is better on one side. No effect without a mirror table.
  void set_mirrored(bool on) noexcept { mirrored_ = on && model_->has_mirror; }
  bool mirrored() const noexcept { return mirrored_; }

  // One control step. Writes joint offsets from the default pose (rad) and returns true.
  // Returns false, leaving `offsets` and its own state alone, if an input or an answer is not a finite number.
  [[nodiscard]] bool step(const Sensors& sensors, const Command& command, JointVec& offsets) noexcept;

  const Model& model() const noexcept { return *model_; }

 private:
  const Model* model_;
  JointVec last_action_{};
  double phase_ = 0;  // of the gait, 0 to 1
  bool mirrored_ = false;
};

}  // namespace soccat
