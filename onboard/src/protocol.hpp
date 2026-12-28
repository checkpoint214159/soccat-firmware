// Messages between soccat-control and the Python API, over a local SOCK_SEQPACKET socket. One message is one packet.
// python/soccat_onboard.py describes the same layouts; raise kProtocol when one changes.
#pragma once

#include <cstdint>
#include <type_traits>

#include "controller.hpp"

namespace soccat {

inline constexpr std::uint32_t kProtocol = 1;

enum class MessageType : std::uint32_t { hello = 1, state = 2, event = 3 };

// Sent once to a new client.
struct HelloMessage {
  MessageType type = MessageType::hello;
  std::uint32_t protocol = kProtocol;
  std::uint32_t calibrated;
  std::uint32_t policies;  // bit 0 main, 1 stairs, 2 kick
  char main_sha256[64];    // of the ONNX file the main policy was made from
};

// Sent after every step.
struct StateMessage {
  MessageType type = MessageType::state;
  std::uint32_t tick;
  double yaw;
  float joint_pos[kJoints], joint_vel[kJoints], target[kJoints];
  float gyro[3], gravity[3], twist[3];
  float volts, work_ms;
  std::uint32_t alerts, failed_reads, late;
  std::uint32_t answered;  // id of the last arm or disarm carried out; `refusal` says why it was not, if so
  std::uint8_t celsius[kJoints];
  Mode mode;
  Driving driving;
  std::uint8_t has_sensors, fallen, sitting, power_trouble, pad[6];
  char why_limp[160], refusal[160];
};

struct EventMessage {
  MessageType type = MessageType::event;
  char text[160];
};

enum class Order : std::uint32_t { none = 0, arm = 1, disarm = 2 };

// From the client, on every state it gets. Without one for link_timeout_s the robot stands still.
struct CommandMessage {
  std::uint32_t protocol;
  std::uint32_t id;  // of the order: a new one is carried out once
  Order order;
  float twist[3];
  float upper[kUpper];  // NaN: leave it to the policy
  std::uint8_t sit, stairs, hold_heading;
  std::uint8_t kick;  // 0: none; otherwise a number that differs from the last kick's
};

static_assert(sizeof(HelloMessage) == 80 && sizeof(StateMessage) == 616 && sizeof(EventMessage) == 164 &&
              sizeof(CommandMessage) == 52);
static_assert(std::is_trivially_copyable_v<StateMessage> && std::is_trivially_copyable_v<CommandMessage>);

}  // namespace soccat
