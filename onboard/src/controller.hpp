// The 50 Hz loop's logic, and the only code that moves the robot.
//
// Modes: limp (torque off, the mode after every start), arming (a 2 s ramp to the default pose), on (a policy is in
// control). Only arm() switches the torque on. While on, a policy always runs: "stop" means stand still, not let go.
//
// It behaves as control.py in MicroSocCat's runtime does, from sensors to joint targets. What an action such as "walk
// to" or "wave" consists of stays in Python, which sends the resulting Command several times a second.
#pragma once

#include <optional>
#include <string>
#include <string_view>

#include "body.hpp"

namespace soccat {

// The robot as the controller sees it, so that tests can stand in for Body.
class RobotIo {
 public:
  virtual ~RobotIo() = default;
  virtual void setup() = 0;  // throws BusError
  virtual BusResult torque(bool on) noexcept = 0;
  virtual void let_go() noexcept = 0;
  virtual BusResult read(Reading& out) noexcept = 0;
  virtual BusResult write(const JointVec& targets) noexcept = 0;
  virtual BusResult read_health(Health& out) noexcept = 0;
  virtual BusResult write_pwm_cap(double pack_volts) noexcept = 0;
};

class BodyIo final : public RobotIo {
 public:
  explicit BodyIo(Body& body) : body_(body) {}
  void setup() override { body_.setup(); }
  BusResult torque(bool on) noexcept override { return body_.torque(on); }
  void let_go() noexcept override { body_.let_go(); }
  BusResult read(Reading& out) noexcept override { return body_.read(out); }
  BusResult write(const JointVec& targets) noexcept override { return body_.write(targets); }
  BusResult read_health(Health& out) noexcept override { return body_.read_health(out); }
  BusResult write_pwm_cap(double volts) noexcept override { return body_.write_pwm_cap(volts); }

 private:
  Body& body_;
};

// Head and arm joints that gestures may take over from the policy.
inline constexpr std::array<std::string_view, 6> kUpperJoints{
    "neck_yaw", "head_pitch", "left_shoulder_pitch", "left_shoulder_roll", "right_shoulder_pitch", "right_shoulder_roll"};
inline constexpr std::size_t kUpper = kUpperJoints.size();

// What the robot is asked to do now. It holds until the next one, or until the link times out.
struct Request {
  Vec3 twist{};
  bool sit = false, stairs = false;
  std::uint8_t kick = 0;                  // 0: none. Each kick has a number other than the last one's
  bool hold_heading = false;              // steer back to the held heading while told to walk without turning
  std::array<float, kUpper> upper;        // rad; NaN leaves the joint to the policy
  Request() { upper.fill(__builtin_nanf("")); }
};

struct Safety {
  bool calibrated = false;
  double min_volts = 6.4;
  double max_volts = 9;  // more is not the supply this robot was set up for
  double max_celsius = 70, link_timeout_s = 0.5;
  // Off: joint targets are clipped at the joint limits. On: a target may lie past a limit, for more force, while the
  // joint itself is far from it. Joints then reach their end stops faster. Not tried on a real joint yet.
  bool ease_end_stops = false;
};

struct PolicySet {
  const Model* main;             // required
  const Model* stairs = nullptr;
  const Model* kick = nullptr;
};

enum class Mode : std::uint8_t { limp, arming, on };
enum class Driving : std::uint8_t { main, stairs, kick };

class EventLog {
 public:
  virtual ~EventLog() = default;
  virtual void event(double now, const char* text) noexcept = 0;
};

class Controller {
 public:
  // `now` is a steady clock in seconds throughout. The models must agree on the robot; throws ModelError if not.
  Controller(RobotIo& io, const PolicySet& policies, const Safety& safety, EventLog& log, double now);

  // Switch the motors on and ease to the default pose. Returns why not, or an empty string.
  std::string arm(double now);
  void disarm(double now, const char* why) noexcept { go_limp(now, why); }
  void request(double now, const Request& r) noexcept;  // ignored if a number in it is infinite, or not one
  void tick(double now) noexcept;

  Mode mode() const noexcept { return mode_; }
  const char* why_limp() const noexcept { return why_limp_.data(); }
  Driving driving() const noexcept { return kicking_ ? Driving::kick : stairs_on_ ? Driving::stairs : Driving::main; }
  bool fallen() const noexcept { return fallen_; }
  bool sitting() const noexcept { return sit_; }
  bool power_trouble() const noexcept { return forced_sit_; }
  const Vec3& twist() const noexcept { return twist_; }
  const JointVec& target() const noexcept { return target_; }
  const std::optional<Reading>& reading() const noexcept { return reading_; }
  const Health& health() const noexcept { return health_; }
  std::uint32_t failed_reads() const noexcept { return total_fails_; }

 private:
  using Text = std::array<char, 160>;

  void go_limp(double now, const char* why) noexcept;
  void watch_power(double now) noexcept;
  void watch_alerts(double now) noexcept;
  void watch_falls(double now) noexcept;
  void act(double now) noexcept;
  bool run_kick(double now, JointVec& offsets, bool& ok) noexcept;
  bool pick_side(bool mirrored, double now) const noexcept;
  Vec3 hold_heading(double now) noexcept;
  void blend_gesture(double now, JointVec& target) noexcept;
  void send(double now, const JointVec& target) noexcept;
  void set_sit(bool sit, double now) noexcept;
  bool moving() const noexcept { return twist_[0] != 0 || twist_[1] != 0 || twist_[2] != 0; }
  float asked(std::size_t upper_joint) const noexcept;  // 0 where nothing is asked
  __attribute__((format(printf, 3, 4))) void log(double now, const char* format, ...) noexcept;

  RobotIo& io_;
  const Model& model_;  // the main one, which also describes the robot
  Safety safety_;
  EventLog& log_;
  double dt_;
  Policy main_;
  std::optional<Policy> stairs_, kick_;
  std::array<std::size_t, kUpper> upper_at_;  // joint index of each

  Mode mode_ = Mode::limp;
  Text why_limp_{};
  bool torque_unconfirmed_ = false;
  std::optional<Reading> reading_;
  Health health_{};
  std::uint32_t read_fails_ = 0, total_fails_ = 0;
  std::uint32_t alerts_ = 0;
  double health_at_;
  int bad_power_ = 0, hot_ = 0;

  Request request_;
  double request_at_;
  bool link_lost_ = true;
  Vec3 twist_{};
  bool sit_ = false, forced_sit_ = false;
  double posture_at_;

  std::optional<double> armed_at_;  // empty until the first step after arm(), which itself takes a while
  JointVec start_{}, target_;
  bool stairs_on_ = false, kicking_ = false;
  std::uint8_t kick_number_ = 0;
  double kick_at_ = 0;
  bool fallen_ = false;
  double fallen_at_ = 0;
  std::optional<double> upright_at_;

  struct Hold {
    double since;
    std::optional<double> heading;
    double sum;
  };
  std::optional<Hold> hold_;
  std::optional<double> moving_since_;
  std::optional<std::array<float, kUpper>> gesture_;  // where the taken-over joints are now
};

}  // namespace soccat
