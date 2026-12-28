#include "link.hpp"

#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <stdexcept>

namespace soccat {

Link::Link(const std::string& path, const HelloMessage& hello) : path_(path), hello_(hello) {
  sockaddr_un address{};
  address.sun_family = AF_UNIX;
  if (path.empty() || path.size() >= sizeof address.sun_path) throw std::runtime_error(path + ": bad socket path");
  std::memcpy(address.sun_path, path.data(), path.size());
  const auto* where = reinterpret_cast<const sockaddr*>(&address);

  // A socket file left by a crash refuses connections; a live one does not.
  const int probe = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0);
  const bool in_use = probe >= 0 && connect(probe, where, sizeof address) == 0;
  const bool stale = !in_use && errno == ECONNREFUSED;
  if (probe >= 0) close(probe);
  if (in_use) throw std::runtime_error(path + ": another soccat-control is running");
  if (stale) unlink(path.c_str());

  listener_ = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
  const mode_t before = umask(0177);  // for this user only
  const bool ok = listener_ >= 0 && bind(listener_, where, sizeof address) == 0 && listen(listener_, 1) == 0;
  const std::string why = std::strerror(errno);
  umask(before);
  if (!ok) {
    if (listener_ >= 0) close(listener_);
    throw std::runtime_error("cannot make the socket " + path + ": " + why);
  }
}

Link::~Link() {
  drop_client();
  close(listener_);
  unlink(path_.c_str());
}

void Link::drop_client() noexcept {
  if (client_ >= 0) close(client_);
  client_ = -1;
}

bool Link::accept_client() noexcept {
  if (client_ >= 0) return false;
  client_ = accept4(listener_, nullptr, nullptr, SOCK_NONBLOCK | SOCK_CLOEXEC);
  if (client_ >= 0) send(hello_);
  return client_ >= 0;
}

std::optional<CommandMessage> Link::receive() noexcept {
  while (client_ >= 0) {
    CommandMessage m;
    const ssize_t n = recv(client_, &m, sizeof m, MSG_DONTWAIT | MSG_TRUNC);
    if (n == static_cast<ssize_t>(sizeof m) && m.protocol == kProtocol) return m;
    if (n < 0 && (errno == EAGAIN || errno == EINTR)) return {};
    if (n <= 0) drop_client();
    // anything else is not one of our messages: skip it
  }
  return {};
}

void Link::send_bytes(const void* data, std::size_t size) noexcept {
  if (client_ < 0) return;
  if (::send(client_, data, size, MSG_DONTWAIT | MSG_NOSIGNAL) < 0 && errno != EAGAIN && errno != EINTR) drop_client();
}

}  // namespace soccat
