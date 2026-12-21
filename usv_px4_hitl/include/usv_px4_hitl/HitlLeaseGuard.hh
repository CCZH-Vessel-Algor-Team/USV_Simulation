// Copyright 2026 CCZH Vessel Algorithm Team
// Licensed under the Apache License, Version 2.0.
#pragma once
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <optional>

namespace usv_px4_hitl {
// Pure state machine; caller serializes access and must supply independently
// measured HIL mode, sensor and simulation-clock health.
class HitlLeaseGuard {
public:
  using Clock = std::chrono::steady_clock;
  struct Output {double left{0.0}, right{0.0};};
  HitlLeaseGuard(Clock::duration timeout, double scale)
  : timeout_(timeout), scale_(scale),
    valid_(timeout > Clock::duration::zero() && std::isfinite(scale) && scale > 0) {}
  bool Authorize(uint64_t session, Clock::time_point now)
  {
    if (!valid_ || authorized_ || !session || session <= session_) return false;
    session_ = session; sequence_ = 0; receipt_ = now; lastCheck_ = now;
    output_ = {}; authorized_ = true;
    return true;
  }
  void Revoke() {authorized_ = false; receipt_.reset(); lastCheck_.reset(); output_ = {};}
  bool Accept(uint64_t session, uint64_t sequence, double left, double right,
    bool armed, bool hil, bool sensors, bool advancing, Clock::time_point now)
  {
    if (!authorized_) return false;
    if (session != session_ || sequence == 0 || sequence <= sequence_ ||
      !armed || !hil || !sensors || !advancing || !std::isfinite(left) ||
      !std::isfinite(right) || Expired(now)) {
      Revoke();
      return false;
    }
    sequence_ = sequence; receipt_ = now; lastCheck_ = now;
    output_ = {std::clamp(std::clamp(left, -1.0, 1.0) * scale_, -1000.0, 8529.75),
      std::clamp(std::clamp(right, -1.0, 1.0) * scale_, -1000.0, 8529.75)};
    return true;
  }
  Output Get(Clock::time_point now, bool armed, bool hil, bool sensors, bool advancing)
  {
    if (authorized_ && (!armed || !hil || !advancing || !sensors || Expired(now))) Revoke();
    if (authorized_) lastCheck_ = now;
    return authorized_ ? output_ : Output{};
  }
  bool Authorized() const {return authorized_;}
 private:
  bool Expired(Clock::time_point now) const
  {
    return !receipt_ || !lastCheck_ || now < *lastCheck_ || now < *receipt_ ||
      now - *receipt_ >= timeout_;
  }
  Clock::duration timeout_;
  double scale_;
  bool valid_{false}, authorized_{false};
  uint64_t session_{0}, sequence_{0};
  std::optional<Clock::time_point> receipt_;
  std::optional<Clock::time_point> lastCheck_;
  Output output_{};
};
}  // namespace usv_px4_hitl
