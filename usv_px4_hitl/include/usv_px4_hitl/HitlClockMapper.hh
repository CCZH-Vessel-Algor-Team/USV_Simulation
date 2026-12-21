// Copyright 2026 CCZH Vessel Algorithm Team
// Licensed under the Apache License, Version 2.0.
#pragma once
#include <array>
#include <chrono>
#include <cstdint>
#include <limits>
#include <optional>
#include <vector>

namespace usv_px4_hitl {
class HitlClockMapper {
public:
  using Clock = std::chrono::steady_clock;
  using Nanoseconds = std::chrono::nanoseconds;
  enum class Policy {Strict, Telemetry};
  struct TimingSample {
    int64_t simulationNs, epochNs, receiptNs;
  };
  HitlClockMapper(Nanoseconds maxGap, Nanoseconds maxDrift,
    Policy policy = Policy::Strict)
  : maxGap_(maxGap), maxDrift_(maxDrift), policy_(policy) {}

  std::optional<int64_t> Map(int64_t simNs, int64_t epochNs, Clock::time_point received)
  {
    if (faulted_) return std::nullopt;
    reason_ = "none";
    trace_[traceNext_] = {simNs, epochNs,
      std::chrono::duration_cast<Nanoseconds>(received.time_since_epoch()).count()};
    traceNext_ = (traceNext_ + 1) % trace_.size();
    if (traceCount_ < trace_.size()) ++traceCount_;
    if (simNs < 0 || epochNs <= 0 || maxGap_.count() <= 0 ||
      maxDrift_.count() < 0) {
      return Reject("invalid input/configuration");
    }
    if (!initialized_) {
      initialized_ = true;
      simBase_ = simLast_ = simNs;
      epochBase_ = epochNs;
      arrivalBase_ = arrivalLast_ = received;
      return epochNs;
    }
    sampleDelta_ = simNs - simLast_;
    arrivalGap_ = std::chrono::duration_cast<Nanoseconds>(received - arrivalLast_).count();
    if (simNs <= simLast_) return Reject("non-increasing sample time");
    if (policy_ == Policy::Strict && epochNs < epochBase_) return Reject("system clock rewound");
    if (received <= arrivalLast_) return Reject("non-increasing receipt time");
    if (policy_ == Policy::Strict && InputGapExceeded()) return Reject("input gap");
    const auto simElapsed = simNs - simBase_;
    const auto elapsed = std::chrono::duration_cast<Nanoseconds>(received - arrivalBase_).count();
    simulationDrift_ = simElapsed - elapsed;
    if (policy_ == Policy::Strict) {
      systemDrift_ = epochNs - epochBase_ - elapsed;
      if (SimulationDriftExceeded()) return Reject("simulation/receipt clock drift");
      if (systemDrift_ > maxDrift_.count() || systemDrift_ < -maxDrift_.count())
        return Reject("system/receipt clock drift");
    }
    if (simElapsed > std::numeric_limits<int64_t>::max() - epochBase_)
      return Reject("timestamp overflow");
    simLast_ = simNs;
    arrivalLast_ = received;
    return epochBase_ + simElapsed;
  }
  bool Healthy(Clock::time_point now) const
  {
    return initialized_ && !faulted_ && now >= arrivalLast_ && now - arrivalLast_ < maxGap_;
  }
  bool Faulted() const {return faulted_;}
  const char *FailureReason() const {return reason_;}
  int64_t SampleDeltaNs() const {return sampleDelta_;}
  int64_t ArrivalGapNs() const {return arrivalGap_;}
  bool InputGapExceeded() const {return Nanoseconds(arrivalGap_) >= maxGap_;}
  int64_t SimulationDriftNs() const {return simulationDrift_;}
  bool SimulationDriftExceeded() const
  {
    return simulationDrift_ > maxDrift_.count() || simulationDrift_ < -maxDrift_.count();
  }
  int64_t SystemDriftNs() const {return systemDrift_;}
  // Fixed-size diagnostic ring, frozen on the first latched fault. No allocation on Map.
  std::vector<TimingSample> TimingTrace() const
  {
    std::vector<TimingSample> result;
    result.reserve(traceCount_);
    const auto first = (traceNext_ + trace_.size() - traceCount_) % trace_.size();
    for (size_t i = 0; i < traceCount_; ++i)
      result.push_back(trace_[(first + i) % trace_.size()]);
    return result;
  }
  void Reset()
  {
    initialized_ = false; faulted_ = false; reason_ = "none";
    sampleDelta_ = arrivalGap_ = simulationDrift_ = systemDrift_ = 0;
    traceNext_ = traceCount_ = 0;
  }
private:
  std::optional<int64_t> Reject(const char *reason)
  {
    faulted_ = policy_ == Policy::Strict;
    reason_ = reason;
    return std::nullopt;
  }
  Nanoseconds maxGap_, maxDrift_;
  Policy policy_;
  bool initialized_{false}, faulted_{false};
  int64_t simBase_{0}, simLast_{0}, epochBase_{0};
  Clock::time_point arrivalBase_{}, arrivalLast_{};
  const char *reason_{"none"};
  int64_t sampleDelta_{0}, arrivalGap_{0}, simulationDrift_{0}, systemDrift_{0};
  std::array<TimingSample, 32> trace_{};
  size_t traceNext_{0}, traceCount_{0};
};
}  // namespace usv_px4_hitl
