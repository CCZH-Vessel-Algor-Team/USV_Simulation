// Copyright 2026 CCZH Vessel Algorithm Team
// Licensed under the Apache License, Version 2.0.
#pragma once
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <optional>

namespace usv_px4_hitl {
// Body FLU, Tesla and Pascal; MAVROS performs the remaining conversions.
class HitlSensorAssembler {
public:
  using Clock = std::chrono::steady_clock;
  using Vec = std::array<double, 3>;
  struct Sample {
    Vec acceleration{}, angularVelocity{}, magneticField{};
    double pressurePa{0}, pressureAltitudeM{0}, temperatureC{0};
    uint32_t fieldsUpdated{0};
  };
  static constexpr uint32_t kImuFields = 0x3f, kMagFields = 0x1c0;
  static constexpr uint32_t kBarometerFields = 0x1a00;
  explicit HitlSensorAssembler(Clock::duration timeout) : timeout_(timeout) {}
  bool MagneticField(const Vec &v, Clock::time_point now)
  {
    if (!Valid(v) || (magTime_ && now <= *magTime_)) {
      magTime_.reset(); magPending_ = false; return false;
    }
    mag_ = v; magTime_ = now; magPending_ = true; return true;
  }
  bool Pressure(double p, double altitude, double temperature, Clock::time_point now)
  {
    if (!std::isfinite(p) || p <= 0 || !std::isfinite(altitude) ||
      !std::isfinite(temperature) || (pressureTime_ && now <= *pressureTime_)) {
      pressureTime_.reset(); pressurePending_ = false; return false;
    }
    pressure_ = p; altitude_ = altitude; temperature_ = temperature;
    pressureTime_ = now; pressurePending_ = true; return true;
  }
  std::optional<Sample> Imu(const Vec &acc, const Vec &gyro, Clock::time_point now)
  {
    if (timeout_ <= Clock::duration::zero() || !Valid(acc) || !Valid(gyro) ||
      (imuTime_ && now <= *imuTime_)) {
      imuTime_.reset(); return std::nullopt;
    }
    imuTime_ = now;
    auto s = TakeAuxiliaryUpdates(now);
    s.acceleration = acc;
    s.angularVelocity = gyro;
    s.fieldsUpdated |= kImuFields;
    return s;
  }
  Sample TakeAuxiliaryUpdates(Clock::time_point now)
  {
    Sample s;
    if (Fresh(magTime_, now) && magPending_) {
      s.magneticField = mag_; s.fieldsUpdated |= kMagFields; magPending_ = false;
    }
    if (Fresh(pressureTime_, now) && pressurePending_) {
      s.pressurePa = pressure_; s.pressureAltitudeM = altitude_; s.temperatureC = temperature_;
      s.fieldsUpdated |= kBarometerFields; pressurePending_ = false;
    }
    return s;
  }
  bool Healthy(Clock::time_point now) const
  {
    return timeout_ > Clock::duration::zero() && Fresh(imuTime_, now) &&
      Fresh(magTime_, now) && Fresh(pressureTime_, now);
  }
  void Reset()
  {
    imuTime_.reset(); magTime_.reset(); pressureTime_.reset();
    magPending_ = pressurePending_ = false;
  }
private:
  static bool Valid(const Vec &v)
  {
    return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
  }
  bool Fresh(const std::optional<Clock::time_point> &t, Clock::time_point now) const
  {
    return t && now >= *t && now - *t < timeout_;
  }
  Clock::duration timeout_;
  std::optional<Clock::time_point> imuTime_, magTime_, pressureTime_;
  Vec mag_{};
  double pressure_{0}, altitude_{0}, temperature_{0};
  bool magPending_{false}, pressurePending_{false};
};
}  // namespace usv_px4_hitl
