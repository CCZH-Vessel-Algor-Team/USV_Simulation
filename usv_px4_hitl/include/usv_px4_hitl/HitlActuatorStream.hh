// Copyright 2026 CCZH Vessel Algorithm Team
// Licensed under the Apache License, Version 2.0.
#pragma once
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include "usv_px4_hitl/HitlClockMapper.hh"
#include "usv_px4_hitl/HitlFreshness.hh"

namespace usv_px4_hitl {

struct HitlActuatorFrame {
  uint64_t timeUsec{0}, flags{0};
  uint8_t mode{0};
  std::array<float, 16> controls{};
};

// Official PX4 1.18 PWMSim/HIL contract: normalized controls, mode bits,
// flags == 0, monotonically advancing FCU sample time. No motor/function or
// sign is inferred from a channel number.
class HitlActuatorStream {
public:
  using Clock = HitlClockMapper::Clock;
  struct Sample {double left, right; int64_t stampNs;};

  HitlActuatorStream(std::chrono::nanoseconds timeout, std::chrono::nanoseconds drift,
    int left, int right, int leftSign, int rightSign)
  : timeout_(timeout), mapper_(timeout, drift), received_(timeout),
    left_(left), right_(right), leftSign_(leftSign), rightSign_(rightSign)
  {
    if (timeout.count() <= 0 || drift.count() < 0 || left < 0 || left >= 16 ||
      right < 0 || right >= 16 || left == right ||
      (leftSign != 1 && leftSign != -1) || (rightSign != 1 && rightSign != -1))
      throw std::invalid_argument("explicit distinct actuator channels and +/-1 signs required");
  }

  std::optional<Sample> Observe(const HitlActuatorFrame &frame, int64_t receiptNs,
    int64_t epochNs, Clock::time_point now)
  {
    Check(epochNs, now);  // Returning data cannot erase a previous gap.
    if (faulted_) return std::nullopt;
    if (!frame.timeUsec || frame.timeUsec >
      static_cast<uint64_t>(std::numeric_limits<int64_t>::max() / 1000) ||
      frame.flags != 0 || !std::all_of(frame.controls.begin(), frame.controls.end(),
        [](float value) {return std::isfinite(value) && value >= -1.0f && value <= 1.0f;})) {
      Fault("invalid actuator timestamp, flags or normalized values");
      return std::nullopt;
    }
    if (!received_.Observe(receiptNs, epochNs, now)) {
      Fault("stale, future or replayed actuator receive stamp");
      return std::nullopt;
    }
    const auto mapped = mapper_.Map(static_cast<int64_t>(frame.timeUsec * 1000),
      receiptNs, now);
    if (!mapped) {
      Fault("FCU sample clock duplicated, rewound, drifted or timed out");
      return std::nullopt;
    }
    seen_ = true; lastUsec_ = frame.timeUsec;
    modeReady_ = (frame.mode & (128u | 32u)) == (128u | 32u);
    if (!modeReady_) {
      reason_ = "actuator mode requires armed and HIL bits";
      return std::nullopt;
    }
    // Never restamp a delayed packet with callback time. FCU time provides
    // progression; receive time bounds transport/ROS queue age. The initial
    // constant FCU-to-host offset/transport delay cannot be measured here.
    const int64_t stamp = std::min(receiptNs, *mapped);
    if (stamp <= 0 || stamp > epochNs || epochNs - stamp >= timeout_.count()) {
      Fault("actuator production timestamp expired");
      return std::nullopt;
    }
    reason_ = "fresh actuator input";
    return Sample{frame.controls[left_] * leftSign_, frame.controls[right_] * rightSign_, stamp};
  }

  void Check(int64_t epochNs, Clock::time_point now)
  {
    if (!faulted_ && seen_ && (!mapper_.Healthy(now) || !received_.Healthy(epochNs, now)))
      Fault("actuator input gap or host clock regression");
  }
  void Fault(const std::string &reason)
  {
    if (!faulted_) reason_ = reason;
    faulted_ = true;
  }
  bool Healthy(int64_t epochNs, Clock::time_point now) const
  {
    return !faulted_ && seen_ && modeReady_ &&
      mapper_.Healthy(now) && received_.Healthy(epochNs, now);
  }
  bool Faulted() const {return faulted_;}
  uint64_t LastUsec() const {return lastUsec_;}
  const std::string &Reason() const {return reason_;}
private:
  std::chrono::nanoseconds timeout_;
  HitlClockMapper mapper_;
  HitlFreshness received_;
  int left_, right_, leftSign_, rightSign_;
  uint64_t lastUsec_{0};
  bool seen_{false}, modeReady_{false}, faulted_{false};
  std::string reason_{"awaiting actuator input"};
};

// A process cannot attach to a session already active at its startup. It must
// first observe an inactive guard and then a DIFFERENT, explicitly authorized
// session. A local fault blocks that session even if valid input returns.
class HitlActuatorSession {
public:
  void Observe(bool authorized, uint64_t session, bool ready)
  {
    authorized_ = authorized; current_ = session; ready_ = ready;
    if (!authorized) {
      if (bound_) blocked_ = bound_;
      bound_ = sequence_ = 0;
      baseline_ = true; baselineSession_ = session;
    } else if (!ready || (bound_ && bound_ != session)) {
      Drop();
    }
  }
  bool Bind()
  {
    if (bound_) return authorized_ && ready_ && bound_ == current_;
    if (!baseline_ || !authorized_ || !ready_ || !current_ ||
      current_ == baselineSession_ || current_ == blocked_) return false;
    bound_ = current_; sequence_ = 0; baseline_ = false;
    return true;
  }
  uint64_t Drop()
  {
    const auto old = bound_;
    if (bound_) blocked_ = bound_;
    bound_ = sequence_ = 0; baseline_ = false;
    return old;
  }
  uint64_t Bound() const {return bound_;}
  uint64_t Current() const {return current_;}
  bool BaselineReady() const {return baseline_;}
  uint64_t NextSequence() {return ++sequence_;}
private:
  uint64_t current_{0}, baselineSession_{0}, bound_{0}, blocked_{0}, sequence_{0};
  bool baseline_{false}, authorized_{false}, ready_{false};
};
}  // namespace usv_px4_hitl
