#include "model.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iterator>
#include <set>
#include <span>

namespace soccat {
namespace {

static_assert(std::endian::native == std::endian::little, "the file is little-endian");

constexpr char kMagic[] = {'S', 'C', 'P', 'O', 'L', 'I', 'C', 'Y'};
constexpr std::uint32_t kFormat = 1;
constexpr std::size_t kHeaderBytes = sizeof(kMagic) + 3 * sizeof(std::uint32_t);
constexpr std::size_t kNameBytes = 32;
constexpr std::uint32_t kMaxChecks = 10'000;

// The CRC-32 of zlib and PNG.
std::uint32_t crc32(std::span<const std::byte> data) {
  std::uint32_t crc = ~0u;
  for (std::byte b : data) {
    crc ^= std::to_integer<std::uint32_t>(b);
    for (int i = 0; i < 8; ++i) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
  }
  return ~crc;
}

class Reader {
 public:
  explicit Reader(std::span<const std::byte> data) : data_(data) {}

  template <class T>
  void read(std::span<T> out) {
    if (out.size_bytes() > data_.size()) throw ModelError("the file is cut short");
    std::memcpy(out.data(), data_.data(), out.size_bytes());
    data_ = data_.subspan(out.size_bytes());
    if constexpr (std::is_floating_point_v<T>) {
      if (!std::ranges::all_of(out, [](T v) { return std::isfinite(v); }))
        throw ModelError("the file holds a number that is not finite");
    }
  }

  template <class T, std::size_t N>
  void read(std::array<T, N>& out) {
    read(std::span<T>(out));
  }

  template <class T>
  T value() {
    T v;
    read(std::span<T>(&v, 1));
    return v;
  }

  std::vector<float> floats(std::size_t n) {
    std::vector<float> v(n);
    read(std::span<float>(v));
    return v;
  }

  std::size_t left() const { return data_.size(); }

 private:
  std::span<const std::byte> data_;
};

template <std::size_t N>
MirrorTable<N> read_mirror(Reader& in) {
  MirrorTable<N> t;
  in.read(t.from);
  in.read(t.sign);
  std::set<std::uint32_t> seen(t.from.begin(), t.from.end());
  if (seen.size() != N || *seen.rbegin() != N - 1 ||
      !std::ranges::all_of(t.sign, [](float s) { return s == 1.0f || s == -1.0f; }))
    throw ModelError("the mirror table is not a mirror");
  return t;
}

Model parse(Reader in) {
  Model m;
  std::array<unsigned char, 32> sha;
  in.read(sha);
  for (unsigned char b : sha) {
    m.source_sha256 += "0123456789abcdef"[b >> 4];
    m.source_sha256 += "0123456789abcdef"[b & 15];
  }

  m.control_hz = in.value<std::uint32_t>();
  m.p_gain = in.value<float>();
  for (std::string& name : m.joint_names) {
    std::array<char, kNameBytes> text;
    in.read(text);
    name.assign(text.begin(), std::ranges::find(text, '\0'));
  }
  in.read(m.servo_ids);
  in.read(m.default_pos);
  in.read(m.low);
  in.read(m.high);

  m.gait_period_s = in.value<double>();
  m.can_sit = in.value<std::uint32_t>() != 0;
  m.gets_up = in.value<std::uint32_t>() != 0;
  m.has_mirror = in.value<std::uint32_t>() != 0;
  for (Range& r : m.twist_limits) r = {in.value<float>(), in.value<float>()};
  m.mirror_inputs = read_mirror<kInputs>(in);
  m.mirror_joints = read_mirror<kJoints>(in);

  in.read(m.mean);
  in.read(m.scale);
  for (std::size_t i = 0; i < m.layers.size(); ++i) {
    Layer& l = m.layers[i];
    l.inputs = in.value<std::uint32_t>();
    l.outputs = in.value<std::uint32_t>();
    if (l.inputs != kLayers[i] || l.outputs != kLayers[i + 1])
      throw ModelError("the network has a different shape from the one this program runs");
    l.weights = in.floats(l.inputs * l.outputs);
    l.bias = in.floats(l.outputs);
  }

  const auto checks = in.value<std::uint32_t>();
  if (checks == 0 || checks > kMaxChecks) throw ModelError("the file has no usable recorded answers");
  m.check_inputs.resize(checks);
  m.check_outputs.resize(checks);
  for (InputVec& x : m.check_inputs) in.read(x);
  for (JointVec& y : m.check_outputs) in.read(y);
  if (in.left() != 0) throw ModelError("the file is longer than it should be");

  if (m.control_hz == 0 || !(m.p_gain > 0) || !(m.gait_period_s > 0))
    throw ModelError("the control rate, P gain and gait period must be above zero");
  if (std::ranges::any_of(m.scale, [](float s) { return !(s > 0); }))
    throw ModelError("an input scale is not above zero");
  if (std::set<std::uint32_t>(m.servo_ids.begin(), m.servo_ids.end()).size() != kJoints)
    throw ModelError("two joints share a servo ID");
  for (std::size_t i = 0; i < kJoints; ++i)
    if (!(m.low[i] <= m.default_pos[i] && m.default_pos[i] <= m.high[i]))
      throw ModelError(m.joint_names[i] + ": the default position is outside its limits");
  for (const Range& r : m.twist_limits)
    if (!(r.low <= 0 && 0 <= r.high)) throw ModelError("the speed limits must include standing still");
  return m;
}

}  // namespace

Model load_model(const std::string& path) {
  std::ifstream file(path, std::ios::binary);
  if (!file) throw ModelError(path + ": cannot open it");
  const std::vector<char> raw{std::istreambuf_iterator<char>(file), {}};
  const auto bytes = std::as_bytes(std::span(raw));
  try {
    if (bytes.size() < kHeaderBytes || std::memcmp(raw.data(), kMagic, sizeof(kMagic)) != 0)
      throw ModelError("not a SoCCat policy file");
    Reader header(bytes.subspan(sizeof(kMagic)));
    const auto format = header.value<std::uint32_t>();
    const auto size = header.value<std::uint32_t>();
    const auto crc = header.value<std::uint32_t>();
    if (format != kFormat)
      throw ModelError("file format " + std::to_string(format) + ", this program reads " +
                       std::to_string(kFormat));
    const auto body = bytes.subspan(kHeaderBytes);
    if (body.size() != size) throw ModelError("the file is cut short or has extra data");
    if (crc32(body) != crc) throw ModelError("the checksum does not match: the file is damaged");
    return parse(Reader(body));
  } catch (const ModelError& e) {
    throw ModelError(path + ": " + e.what());
  }
}

}  // namespace soccat
