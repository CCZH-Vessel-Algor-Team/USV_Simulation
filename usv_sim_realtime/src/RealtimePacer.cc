// Copyright 2026 CCZH Vessel Algorithm Team
// Licensed under the Apache License, Version 2.0.
#include <algorithm>
#include <chrono>
#include <optional>
#include <thread>

#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>

namespace usv_sim_realtime
{
// The staged world disables Gazebo's own rate limiter. Pace actual physics
// steps at 1x; do not rewrite the simulation clock or sensor timestamps.
class RealtimePacer final : public gz::sim::System,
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
    if (!origin_ || info.dt != stepSize_ || info.simTime - previousSimTime_ != info.dt) {
      // A resume, seek or step-size change starts a new pacing interval.
      origin_ = now - info.simTime;
      stepSize_ = info.dt;
    } else {
      auto deadline = *origin_ + info.simTime;
      // Keep short overruns recoverable without racing through long stalls.
      constexpr auto catchUpBudget = std::chrono::milliseconds(40);
      if (now - deadline > catchUpBudget) {
        deadline = now - catchUpBudget;
        origin_ = deadline - info.simTime;
      }
      const auto earliest = previousStep_ + info.dt * 9 / 10;
      std::this_thread::sleep_until(std::max(deadline, earliest));
    }
    previousSimTime_ = info.simTime;
    previousStep_ = Clock::now();
  }

  void Reset(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &) override
  {
    origin_.reset();
  }

private:
  std::optional<Clock::time_point> origin_;
  Clock::time_point previousStep_{};
  Clock::duration previousSimTime_{};
  Clock::duration stepSize_{};
};
}  // namespace usv_sim_realtime

GZ_ADD_PLUGIN(usv_sim_realtime::RealtimePacer, gz::sim::System,
  gz::sim::ISystemPreUpdate, gz::sim::ISystemReset)
