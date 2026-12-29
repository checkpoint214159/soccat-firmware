#pragma once

#include <array>
#include <cstdint>
#include <span>

#include "contract.hpp"

namespace soccat {

using Mat3 = std::array<std::array<double, 3>, 3>;

enum class ImuStatus { ok, no_orientation, frozen };

// The pelvis board's 12 bytes: gyro x, y, z (int16), then x, y, z of the orientation quaternion (half floats).
class ImuDecoder {
 public:
  static constexpr std::size_t kBytes = 12;
  static constexpr int kFrozenAfter = 25;  // the same sample this many times again: half a second

  // `mount`: rows are the trunk's x, y, z in the sensor's axes.
  ImuDecoder(const Mat3& mount, double gyro_degrees_per_count) noexcept;

  // Trunk-frame values. The outputs are only written when it returns ok.
  ImuStatus decode(std::span<const std::uint8_t, kBytes> block, Vec3& gyro, Vec3& gravity, double& yaw) noexcept;

 private:
  Mat3 mount_;
  double unit_;       // rad/s per count
  Mat3 trunk_{};      // trunk to world
  bool has_orientation_ = false;
  std::array<std::uint8_t, kBytes> last_{};
  bool has_last_ = false;
  int repeats_ = 0;
};

}  // namespace soccat
