// Copyright 2026 CCZH Vessel Algorithm Team
// Licensed under the Apache License, Version 2.0.
#include <algorithm>
#include <chrono>
#include <optional>
#include <thread>

#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>

namespace usv_px4_hitl
{
// Used with Gazebo's built-in rate limit disabled. An overrun should not shift
// the deadlines of later steps. Only actual physics steps are scheduled here;
// sensor timestamps and the independent HITL clock checks stay untouched.
class HitlRealtimePacer final : public gz::sim::System,
  public gz::sim::ISystemPreUpdate, public gz::sim::ISystemReset
{
  using Clock = std::chrono::steady_clock;

public:
  void PreUpdate(
    const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &) override
  {
    if (info.paused || info.dt <= Clock::duration::zero()) {
      origin_.reset();
      return;
    }
    const auto now = Clock::now();
    if (!origin_) {
      lastStep_ = now;
      origin_ = lastStep_ - info.simTime;
      return;
    }
    auto deadline = *origin_ + info.simTime;
    // Don't speed through a long load stall or startup backlog. Any time lost
    // beyond this catch-up budget still shows up in the native sensor stream.
    constexpr auto catchUpBudget = std::chrono::milliseconds(40);
    if (now - deadline > catchUpBudget) {
      deadline = now - catchUpBudget;
      origin_ = deadline - info.simTime;
    }
    // After an overrun, keep at least 90% of the nominal step period.
    const auto earliest = lastStep_ + info.dt * 9 / 10;
    std::this_thread::sleep_until(std::max(deadline, earliest));
    lastStep_ = Clock::now();
  }

  void Reset(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &) override
  {
    origin_.reset();
  }

private:
  std::optional<Clock::time_point> origin_;
  Clock::time_point lastStep_;
};
}  // namespace usv_px4_hitl

GZ_ADD_PLUGIN(usv_px4_hitl::HitlRealtimePacer, gz::sim::System,
  gz::sim::ISystemPreUpdate, gz::sim::ISystemReset)
