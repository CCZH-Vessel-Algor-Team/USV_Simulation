// Copyright 2026 CCZH Vessel Algorithm Team
// Licensed under the Apache License, Version 2.0.
#pragma once
#include <chrono>
#include <cstdint>
#include <random>

namespace usv_px4_hitl {

// A replay barrier, not authentication. All timestamps are from the same x86
// system clock; receive timeouts always use steady_clock.
class HitlFreshness {
public:
  using Clock = std::chrono::steady_clock;
  explicit HitlFreshness(Clock::duration timeout) : timeout_(timeout) {}
  bool Observe(int64_t sourceNs, int64_t epochNs, Clock::time_point now)
  {
    if (sourceNs <= 0 || sourceNs > epochNs ||
      epochNs - sourceNs >= std::chrono::duration_cast<std::chrono::nanoseconds>(timeout_).count() ||
      (stamp_ > 0 && (sourceNs <= stamp_ || epochNs < epoch_ || now < receipt_))) {
      seen_ = false;
      return false;
    }
    stamp_ = sourceNs; epoch_ = epochNs; receipt_ = now; seen_ = true;
    return true;
  }
  bool Healthy(int64_t epochNs, Clock::time_point now) const
  {
    return seen_ && epochNs >= epoch_ && now >= receipt_ &&
      now - receipt_ < timeout_ && epochNs >= stamp_ &&
      epochNs - stamp_ < std::chrono::duration_cast<std::chrono::nanoseconds>(timeout_).count();
  }
  void Invalidate() {seen_ = false;}
  void Reset() {seen_ = false; stamp_ = epoch_ = 0; receipt_ = {};}
private:
  Clock::duration timeout_;
  int64_t stamp_{0}, epoch_{0};
  Clock::time_point receipt_{};
  bool seen_{false};
};

// Boot-specific replay barrier. This is not a security credential.
inline uint64_t NewHitlInstanceId()
{
  std::random_device random;
  const uint64_t value = (static_cast<uint64_t>(random()) << 32) ^ random();
  return (value & 0x3fffffffffffffffULL) + 1;
}
}  // namespace usv_px4_hitl
