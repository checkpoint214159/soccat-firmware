#include "serial_port.hpp"

#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstring>

namespace soccat {
namespace {

using namespace std::chrono_literals;

speed_t speed_code(int baud) {
  switch (baud) {
    case 57'600: return B57600;
    case 115'200: return B115200;
    case 1'000'000: return B1000000;
    case 2'000'000: return B2000000;
    case 3'000'000: return B3000000;
    case 4'000'000: return B4000000;
    default: throw BusError("unsupported bus speed " + std::to_string(baud));
  }
}

// Wait until the line is ready for `events`: 1 ready, 0 deadline passed, -1 line gone.
int wait_for(int fd, short events, Clock::time_point deadline) noexcept {
  for (;;) {
    const auto left = std::max<Clock::duration>(deadline - Clock::now(), 0ns);
    const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(left).count();
    const timespec timeout{static_cast<time_t>(ns / 1'000'000'000), static_cast<long>(ns % 1'000'000'000)};
    pollfd p{fd, events, 0};
    const int n = ppoll(&p, 1, &timeout, nullptr);
    if (n < 0 && errno == EINTR) continue;
    if (n <= 0) return n;
    return (p.revents & events) ? 1 : -1;
  }
}

}  // namespace

SerialPort::SerialPort(const std::string& path, int baud) {
  const speed_t speed = speed_code(baud);
  fd_ = open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd_ < 0)
    throw BusError("cannot open " + path + ": " + std::strerror(errno) +
                   ". Is the serial port enabled, free, and are you in the dialout group?");
  termios line{};
  bool ok = ioctl(fd_, TIOCEXCL) == 0 && tcgetattr(fd_, &line) == 0;  // two programs on one bus corrupt each other
  if (ok) {
    line.c_iflag = line.c_oflag = line.c_lflag = 0;
    line.c_cflag = CS8 | CREAD | CLOCAL;
    line.c_cc[VMIN] = line.c_cc[VTIME] = 0;
    ok = cfsetispeed(&line, speed) == 0 && cfsetospeed(&line, speed) == 0 && tcsetattr(fd_, TCSANOW, &line) == 0;
  }
  if (!ok) {
    const std::string why = std::strerror(errno);
    close(fd_);
    throw BusError("cannot set up " + path + ": " + why);
  }
}

SerialPort::~SerialPort() {
  ioctl(fd_, TIOCNXCL);
  close(fd_);
}

void SerialPort::discard_input() noexcept { tcflush(fd_, TCIFLUSH); }

bool SerialPort::write(std::span<const std::uint8_t> data) noexcept {
  const auto deadline = Clock::now() + 50ms;
  while (!data.empty()) {
    const ssize_t n = ::write(fd_, data.data(), data.size());
    if (n >= 0)
      data = data.subspan(static_cast<std::size_t>(n));
    else if (errno == EAGAIN) {
      if (wait_for(fd_, POLLOUT, deadline) != 1) return false;
    } else if (errno != EINTR)
      return false;
  }
  return true;
}

int SerialPort::read(std::span<std::uint8_t> into, Clock::time_point deadline) noexcept {
  for (;;) {
    const int ready = wait_for(fd_, POLLIN, deadline);
    if (ready != 1) return ready;
    const ssize_t n = ::read(fd_, into.data(), into.size());
    if (n > 0) return static_cast<int>(n);
    if (n == 0 || (errno != EAGAIN && errno != EINTR)) return -1;
  }
}

}  // namespace soccat
