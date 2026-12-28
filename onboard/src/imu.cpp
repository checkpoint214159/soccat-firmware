#include "imu.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>

namespace soccat {
namespace {

std::uint16_t u16_at(std::span<const std::uint8_t> b, std::size_t i) noexcept {
  return static_cast<std::uint16_t>(b[i] | b[i + 1] << 8);
}

double half_to_double(std::uint16_t h) noexcept {
  const int exponent = h >> 10 & 31, fraction = h & 1023;
  double v;
  if (exponent == 31)
    v = fraction ? std::numeric_limits<double>::quiet_NaN() : std::numeric_limits<double>::infinity();
  else if (exponent == 0)
    v = std::ldexp(fraction, -24);
  else
    v = std::ldexp(1024 + fraction, exponent - 25);
  return h & 0x8000 ? -v : v;
}

Mat3 rotation(double w, double x, double y, double z) noexcept {
  return {{{1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)},
           {2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)},
           {2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)}}};
}

}  // namespace

ImuDecoder::ImuDecoder(const Mat3& mount, double gyro_degrees_per_count) noexcept
    : mount_(mount), unit_(gyro_degrees_per_count * std::numbers::pi / 180) {}

ImuStatus ImuDecoder::decode(std::span<const std::uint8_t, kBytes> block, Vec3& gyro, Vec3& gravity,
                             double& yaw) noexcept {
  repeats_ = has_last_ && std::ranges::equal(block, last_) ? repeats_ + 1 : 0;
  std::ranges::copy(block, last_.begin());
  has_last_ = true;
  if (repeats_ >= kFrozenAfter) return ImuStatus::frozen;

  // All zeros means the board has no orientation yet: keep the last one.
  if (std::ranges::any_of(block.subspan<6>(), [](std::uint8_t b) { return b != 0; })) {
    double x = half_to_double(u16_at(block, 6)), y = half_to_double(u16_at(block, 8)),
           z = half_to_double(u16_at(block, 10));
    const double n = x * x + y * y + z * z;
    if (std::isfinite(n) && n <= 1.02) {
      const double w = std::sqrt(std::max(0.0, 1 - n)), over = std::max(1.0, std::sqrt(n));
      const Mat3 sensor = rotation(w, x / over, y / over, z / over);
      for (std::size_t r = 0; r < 3; ++r)
        for (std::size_t c = 0; c < 3; ++c)
          trunk_[r][c] = sensor[r][0] * mount_[c][0] + sensor[r][1] * mount_[c][1] + sensor[r][2] * mount_[c][2];
      has_orientation_ = true;
    }
  }
  if (!has_orientation_) return ImuStatus::no_orientation;

  std::array<double, 3> rate;
  for (std::size_t i = 0; i < 3; ++i) rate[i] = static_cast<std::int16_t>(u16_at(block, 2 * i)) * unit_;
  for (std::size_t r = 0; r < 3; ++r) {
    gyro[r] = static_cast<float>(mount_[r][0] * rate[0] + mount_[r][1] * rate[1] + mount_[r][2] * rate[2]);
    gravity[r] = static_cast<float>(-trunk_[2][r]);
  }
  yaw = std::atan2(trunk_[1][0], trunk_[0][0]);
  return ImuStatus::ok;
}

}  // namespace soccat
