// Copyright 2026 CCZH Vessel Algorithm Team
// Licensed under the Apache License, Version 2.0.
#pragma once
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>

namespace usv_px4_hitl {
// Explicit north/east/up m/s; altitude must already be MSL metres.
struct HitlGpsMeasurement {
  double latitudeDeg, longitudeDeg, altitudeMslM, northMps, eastMps, upMps;
};
struct HitlGpsFields {
  int32_t latitude, longitude, altitude;
  uint16_t speed;
  int16_t north, east, down;
  uint16_t course;
};
inline std::optional<HitlGpsFields> EncodeHitlGps(const HitlGpsMeasurement &m)
{
  if (!std::isfinite(m.latitudeDeg) || std::abs(m.latitudeDeg) > 90.0 ||
    !std::isfinite(m.longitudeDeg) || std::abs(m.longitudeDeg) > 180.0 ||
    !std::isfinite(m.altitudeMslM) || !std::isfinite(m.northMps) ||
    !std::isfinite(m.eastMps) || !std::isfinite(m.upMps)) return std::nullopt;
  const double alt = m.altitudeMslM * 1000.0;
  const double n = m.northMps * 100.0, e = m.eastMps * 100.0, d = -m.upMps * 100.0;
  const double speed = std::hypot(n, e);
  if (alt < std::numeric_limits<int32_t>::min() || alt > std::numeric_limits<int32_t>::max() ||
    n < INT16_MIN || n > INT16_MAX || e < INT16_MIN || e > INT16_MAX ||
    d < INT16_MIN || d > INT16_MAX || speed >= UINT16_MAX - 0.5) return std::nullopt;
  uint16_t course = UINT16_MAX;
  if (speed >= 1.0) {
    double angle = std::atan2(e, n) * (18000.0 / 3.14159265358979323846);
    if (angle < 0.0) angle += 36000.0;
    course = static_cast<uint16_t>(std::lround(angle) % 36000);
  }
  return HitlGpsFields{static_cast<int32_t>(std::lround(m.latitudeDeg * 1e7)),
    static_cast<int32_t>(std::lround(m.longitudeDeg * 1e7)),
    static_cast<int32_t>(std::lround(alt)), static_cast<uint16_t>(std::lround(speed)),
    static_cast<int16_t>(std::lround(n)), static_cast<int16_t>(std::lround(e)),
    static_cast<int16_t>(std::lround(d)), course};
}
}  // namespace usv_px4_hitl
