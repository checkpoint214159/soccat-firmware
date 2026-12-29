// The 68 inputs and 16 outputs every SoCCat policy shares: docs/obs_contract.md in soccat_rl.
// tools/export_policy.py refuses a model with any other layout, so these are constants here.
#pragma once

#include <array>
#include <cstddef>

namespace soccat {

inline constexpr std::size_t kJoints = 16;

inline constexpr std::size_t kGyroAt = 0;
inline constexpr std::size_t kGravityAt = kGyroAt + 3;
inline constexpr std::size_t kJointPosAt = kGravityAt + 3;
inline constexpr std::size_t kJointVelAt = kJointPosAt + kJoints;
inline constexpr std::size_t kLastActionAt = kJointVelAt + kJoints;
inline constexpr std::size_t kTwistAt = kLastActionAt + kJoints;
inline constexpr std::size_t kHeadAt = kTwistAt + 3;
inline constexpr std::size_t kSitAt = kHeadAt + 2;
inline constexpr std::size_t kBodyAt = kSitAt + 1;
inline constexpr std::size_t kClockAt = kBodyAt + 6;
inline constexpr std::size_t kInputs = kClockAt + 2;

static_assert(kInputs == 68 && kSitAt == 59 && kClockAt == 66);

inline constexpr std::array<std::size_t, 5> kLayers{kInputs, 512, 256, 128, kJoints};

using Vec3 = std::array<float, 3>;
using JointVec = std::array<float, kJoints>;
using InputVec = std::array<float, kInputs>;

}  // namespace soccat
