#pragma once

#include <chrono>
#include <cstdint>
#include <span>
#include <stdexcept>
#include <string>

namespace soccat {

using Clock = std::chrono::steady_clock;

struct BusError : std::runtime_error {
  using std::runtime_error::runtime_error;
};

// A raw serial line, locked against other programs and released on destruction.
class SerialPort {
 public:
  // Throws BusError if the line cannot be opened, is in use or does not support the speed.
  explicit SerialPort(const std::string& path, int baud = 1'000'000);
  ~SerialPort();
  SerialPort(const SerialPort&) = delete;
  SerialPort& operator=(const SerialPort&) = delete;

  // Throw away what has arrived and not been read.
  void discard_input() noexcept;

  // False if the line is gone or takes no data for 50 ms.
  [[nodiscard]] bool write(std::span<const std::uint8_t> data) noexcept;

  // Bytes read, 0 at the deadline, -1 if the line is gone.
  [[nodiscard]] int read(std::span<std::uint8_t> into, Clock::time_point deadline) noexcept;

 private:
  int fd_;
};

}  // namespace soccat
