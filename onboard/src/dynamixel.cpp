#include "dynamixel.hpp"

#include <algorithm>

namespace soccat {
namespace {

using namespace std::chrono_literals;

constexpr std::array<std::uint8_t, 4> kHead{0xFF, 0xFF, 0xFD, 0x00};
constexpr std::uint8_t kRead = 0x02, kWrite = 0x03, kStatus = 0x55, kSyncRead = 0x82, kBroadcast = 0xFE;
constexpr std::size_t kIdAt = 4, kLengthAt = 5, kInstructionAt = 7;
// Longest packet accepted, counted after the length field. Answers here are far shorter; a damaged length must not
// make the parser wait for bytes that never come.
constexpr std::size_t kMaxLength = 128;

constexpr auto kCrcTable = [] {
  std::array<std::uint16_t, 256> t{};
  for (unsigned i = 0; i < 256; ++i) {
    unsigned c = i << 8;
    for (int bit = 0; bit < 8; ++bit) c = c & 0x8000 ? c << 1 ^ 0x8005 : c << 1;
    t[i] = static_cast<std::uint16_t>(c);
  }
  return t;
}();

constexpr std::uint8_t low(unsigned v) { return static_cast<std::uint8_t>(v & 0xFF); }

}  // namespace

std::uint16_t crc16(std::span<const std::uint8_t> data) noexcept {
  std::uint16_t c = 0;
  for (std::uint8_t b : data) c = static_cast<std::uint16_t>(c << 8 ^ kCrcTable[(c >> 8 ^ b) & 0xFF]);
  return c;
}

Packet::Packet(std::uint8_t id, std::uint8_t instruction) noexcept {
  for (std::uint8_t b : kHead) raw(b);
  raw(id);
  raw(0);  // length, filled in by finish()
  raw(0);
  raw(instruction);
}

void Packet::raw(std::uint8_t v) noexcept {
  if (size_ < data_.size()) data_[size_++] = v;
}

Packet& Packet::u8(std::uint8_t v) noexcept {
  raw(v);
  // "Byte stuffing": the header must not appear inside a packet, so FF FF FD is sent as FF FF FD FD.
  if (v == 0xFD && size_ >= kInstructionAt + 3 && data_[size_ - 2] == 0xFF && data_[size_ - 3] == 0xFF) raw(0xFD);
  return *this;
}

Packet& Packet::u16(std::uint16_t v) noexcept { return u8(low(v)).u8(low(v >> 8)); }

Packet& Packet::u32(std::uint32_t v) noexcept {
  return u16(static_cast<std::uint16_t>(v)).u16(static_cast<std::uint16_t>(v >> 16));
}

std::span<const std::uint8_t> Packet::finish() noexcept {
  const std::size_t length = size_ - kInstructionAt + 2;
  data_[kLengthAt] = low(static_cast<unsigned>(length));
  data_[kLengthAt + 1] = low(static_cast<unsigned>(length >> 8));
  const std::uint16_t crc = crc16({data_.data(), size_});
  raw(low(crc));
  raw(low(crc >> 8));
  return {data_.data(), size_};
}

std::span<std::uint8_t> Parser::room() noexcept {
  if (begin_ > 0) {
    std::copy(data_.begin() + static_cast<std::ptrdiff_t>(begin_), data_.begin() + static_cast<std::ptrdiff_t>(end_),
              data_.begin());
    end_ -= begin_;
    begin_ = 0;
  }
  return std::span(data_).subspan(end_);
}

std::optional<Answer> Parser::next() noexcept {
  for (;;) {
    const std::span<const std::uint8_t> left(data_.data() + begin_, end_ - begin_);
    const auto found = std::ranges::search(left, kHead);
    if (found.empty()) {
      begin_ = end_ - std::min(left.size(), kHead.size() - 1);  // the start of a header may be there
      return {};
    }
    begin_ += static_cast<std::size_t>(found.begin() - left.begin());
    const std::uint8_t* p = data_.data() + begin_;
    const std::size_t have = end_ - begin_;
    if (have < kInstructionAt) return {};
    const std::size_t length = p[kLengthAt] | static_cast<std::size_t>(p[kLengthAt + 1]) << 8;
    if (length < 3 || length > kMaxLength) {
      begin_ += kHead.size();
      continue;
    }
    const std::size_t size = kInstructionAt + length;
    if (have < size) return {};
    if (crc16({p, size - 2}) != (p[size - 2] | p[size - 1] << 8)) {
      begin_ += kHead.size();
      continue;
    }
    std::size_t n = 0;
    for (std::size_t i = kInstructionAt + 1; i < size - 2; ++i) {
      params_[n++] = p[i];
      if (p[i] == 0xFD && p[i - 1] == 0xFF && p[i - 2] == 0xFF && i + 1 < size - 2 && p[i + 1] == 0xFD) ++i;
    }
    begin_ += size;
    return Answer{p[kIdAt], p[kInstructionAt], {params_.data(), n}};
  }
}

std::optional<std::uint32_t> Bus::ask(std::span<const std::uint8_t> packet, std::span<const std::uint8_t> ids,
                                      std::size_t size, std::span<std::uint8_t> out,
                                      std::chrono::microseconds timeout) noexcept {
  port_.discard_input();
  parser_.clear();
  alerts_ = 0;
  if (!port_.write(packet)) return {};
  const auto deadline = Clock::now() + timeout;
  const std::uint32_t all = ids.size() < 32 ? (1u << ids.size()) - 1 : ~0u;
  std::uint32_t got = 0;
  while (got != all) {
    const auto answer = parser_.next();
    if (!answer) {
      const auto room = parser_.room();
      const int n = port_.read(room, deadline);
      if (n < 0) return {};
      if (n == 0) break;
      parser_.added(static_cast<std::size_t>(n));
      continue;
    }
    // Also skips our own question, which some half-duplex adapters send back.
    if (answer->instruction != kStatus || answer->params.size() != size + 1) continue;
    const auto who = std::ranges::find(ids, answer->id);
    if (who == ids.end()) continue;
    const auto k = static_cast<std::size_t>(who - ids.begin());
    error_ = answer->params[0] & 0x7F;
    if (answer->params[0] & 0x80) alerts_ |= 1u << k;
    std::ranges::copy(answer->params.subspan(1), out.begin() + static_cast<std::ptrdiff_t>(k * size));
    got |= 1u << k;
  }
  return got;
}

std::optional<std::uint32_t> Bus::sync_read(std::span<const std::uint8_t> ids, std::uint16_t address,
                                            std::uint16_t size, std::span<std::uint8_t> out,
                                            std::chrono::microseconds timeout) noexcept {
  if (ids.empty() || ids.size() > 32 || out.size() < ids.size() * size) return 0;
  Packet p(kBroadcast, kSyncRead);
  p.u16(address).u16(size);
  for (std::uint8_t id : ids) p.u8(id);
  return ask(p.finish(), ids, size, out, timeout);
}

std::optional<std::uint32_t> Bus::get(std::uint8_t id, std::uint16_t address, std::uint16_t size, int tries) noexcept {
  std::array<std::uint8_t, 4> bytes{};
  if (size > bytes.size()) return {};
  Packet p(id, kRead);
  const auto packet = p.u16(address).u16(size).finish();
  for (; tries > 0; --tries) {
    if (ask(packet, {&id, 1}, size, bytes, 20ms).value_or(0) == 0) continue;
    std::uint32_t v = 0;
    for (std::size_t i = size; i-- > 0;) v = v << 8 | bytes[i];
    return v;
  }
  return {};
}

PutResult Bus::put(std::uint8_t id, std::uint16_t address, std::uint32_t value, std::uint16_t size,
                   int tries) noexcept {
  Packet p(id, kWrite);
  p.u16(address);
  for (unsigned i = 0; i < size; ++i) p.u8(low(value >> 8 * i));
  const auto packet = p.finish();
  auto result = PutResult::no_answer;
  for (; tries > 0 && result != PutResult::ok; --tries)
    if (ask(packet, {&id, 1}, 0, {}, 30ms).value_or(0) != 0) result = error_ == 0 ? PutResult::ok : PutResult::refused;
  return result;
}

}  // namespace soccat
