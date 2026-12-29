// Dynamixel protocol 2.0: packets, and questions to one or many devices on the bus.
// After construction nothing here allocates or throws.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <optional>
#include <span>

#include "serial_port.hpp"

namespace soccat {

std::uint16_t crc16(std::span<const std::uint8_t> data) noexcept;

// One outgoing packet, built in place.
class Packet {
 public:
  Packet(std::uint8_t id, std::uint8_t instruction) noexcept;
  Packet& u8(std::uint8_t v) noexcept;
  Packet& u16(std::uint16_t v) noexcept;
  Packet& u32(std::uint32_t v) noexcept;
  // Fills in the length and checksum. Call once, last.
  std::span<const std::uint8_t> finish() noexcept;

 private:
  void raw(std::uint8_t v) noexcept;
  std::array<std::uint8_t, 256> data_;
  std::size_t size_ = 0;
};

struct Answer {
  std::uint8_t id;
  std::uint8_t instruction;
  std::span<const std::uint8_t> params;  // valid until the next call on the parser
};

// Finds good packets in a stream of bytes; skips noise, damaged packets and cut-off ones.
class Parser {
 public:
  void clear() noexcept { begin_ = end_ = 0; }
  // Room for new bytes; report how many were put there with added().
  std::span<std::uint8_t> room() noexcept;
  void added(std::size_t n) noexcept { end_ += n; }
  std::optional<Answer> next() noexcept;

 private:
  std::array<std::uint8_t, 1024> data_;
  std::size_t begin_ = 0, end_ = 0;
  std::array<std::uint8_t, 256> params_;
};

enum class PutResult { ok, refused, no_answer };

class Bus {
 public:
  explicit Bus(const std::string& port, int baud = 1'000'000) : port_(port, baud) {}

  // Read `size` bytes at `address` from each of up to 32 devices, in one question. Device k's bytes go to
  // out[k * size]. Returns a bit per device that answered, or nothing if the line is gone.
  std::optional<std::uint32_t> sync_read(std::span<const std::uint8_t> ids, std::uint16_t address, std::uint16_t size,
                                         std::span<std::uint8_t> out, std::chrono::microseconds timeout) noexcept;

  // Send a finished packet and expect no answer.
  [[nodiscard]] bool send(std::span<const std::uint8_t> packet) noexcept { return port_.write(packet); }

  std::optional<std::uint32_t> get(std::uint8_t id, std::uint16_t address, std::uint16_t size, int tries = 3) noexcept;
  [[nodiscard]] PutResult put(std::uint8_t id, std::uint16_t address, std::uint32_t value, std::uint16_t size,
                              int tries = 3) noexcept;

  // Did device k of the last question raise its alert flag, which stays up while it has a hardware error?
  std::uint32_t alerts() const noexcept { return alerts_; }

 private:
  // Send, then collect answers with `size` bytes from `ids`.
  std::optional<std::uint32_t> ask(std::span<const std::uint8_t> packet, std::span<const std::uint8_t> ids,
                                   std::size_t size, std::span<std::uint8_t> out,
                                   std::chrono::microseconds timeout) noexcept;
  SerialPort port_;
  Parser parser_;
  std::uint32_t alerts_ = 0;
  std::uint8_t error_ = 0;  // error number in the last answer
};

}  // namespace soccat
