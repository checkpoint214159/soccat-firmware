#pragma once

#include <optional>
#include <string>

#include "protocol.hpp"

namespace soccat {

// The local socket, for one client at a time: whoever drives the robot. Calls never wait, allocate or throw after
// construction.
class Link {
 public:
  // Throws std::runtime_error if the socket cannot be made, or another soccat-control is using it.
  Link(const std::string& path, const HelloMessage& hello);
  ~Link();
  Link(const Link&) = delete;
  Link& operator=(const Link&) = delete;

  // Let a waiting client in if there is none. True if one came in.
  bool accept_client() noexcept;
  // The next message from the client, if it is a sound one.
  std::optional<CommandMessage> receive() noexcept;
  template <class Message>
  void send(const Message& m) noexcept {
    send_bytes(&m, sizeof m);
  }

 private:
  void send_bytes(const void* data, std::size_t size) noexcept;  // dropped if the client does not keep up
  void drop_client() noexcept;

  std::string path_;
  HelloMessage hello_;
  int listener_ = -1, client_ = -1;
};

}  // namespace soccat
