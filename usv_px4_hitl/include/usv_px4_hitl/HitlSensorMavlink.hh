// Copyright 2026 CCZH Vessel Algorithm Team
// Licensed under the Apache License, Version 2.0.
#pragma once
#include <cmath>
#include <cstdint>
#include <optional>
#include <mavros_msgs/mavlink_convert.hpp>
#include "usv_px4_hitl/HitlSensorAssembler.hh"

namespace usv_px4_hitl {
// Encode one HIL_SENSOR frame directly from body FLU/Tesla/Pascal samples.
// The wire message uses body FRD, Gauss and hPa, matching PX4's HIL contract.
class HitlSensorMavlink {
public:
  HitlSensorMavlink(uint8_t system, uint8_t component)
  : system_(system), component_(component) {}

  std::optional<mavros_msgs::msg::Mavlink> Encode(
    const HitlSensorAssembler::Sample &sample, uint64_t timeUsec)
  {
    if (!system_ || !component_ || !timeUsec) return std::nullopt;
    const auto finite = [](const HitlSensorAssembler::Vec &v) {
      return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
    };
    if (!finite(sample.acceleration) || !finite(sample.angularVelocity) ||
      !finite(sample.magneticField) || !std::isfinite(sample.pressurePa) ||
      !std::isfinite(sample.pressureAltitudeM) || !std::isfinite(sample.temperatureC))
      return std::nullopt;
    mavlink::common::msg::HIL_SENSOR sensor{};
    sensor.time_usec = timeUsec;
    // Body FLU -> body FRD (x unchanged, y/z negated).
    sensor.xacc = static_cast<float>(sample.acceleration[0]);
    sensor.yacc = static_cast<float>(-sample.acceleration[1]);
    sensor.zacc = static_cast<float>(-sample.acceleration[2]);
    sensor.xgyro = static_cast<float>(sample.angularVelocity[0]);
    sensor.ygyro = static_cast<float>(-sample.angularVelocity[1]);
    sensor.zgyro = static_cast<float>(-sample.angularVelocity[2]);
    sensor.xmag = static_cast<float>(sample.magneticField[0] * 1.0e4);
    sensor.ymag = static_cast<float>(-sample.magneticField[1] * 1.0e4);
    sensor.zmag = static_cast<float>(-sample.magneticField[2] * 1.0e4);
    sensor.abs_pressure = static_cast<float>(sample.pressurePa * 1.0e-2);
    sensor.diff_pressure = 0.0f;
    sensor.pressure_alt = static_cast<float>(sample.pressureAltitudeM);
    sensor.temperature = static_cast<float>(sample.temperatureC);
    sensor.fields_updated = sample.fieldsUpdated;
    sensor.id = 0;
    mavlink::mavlink_message_t wire{};
    mavlink::MsgMap map(wire);
    sensor.serialize(map);
    const auto info = sensor.get_message_info();
    mavlink::mavlink_finalize_message_buffer(
      &wire, system_, component_, &status_, info.min_length, info.length, info.crc_extra);
    mavros_msgs::msg::Mavlink out{};
    if (!mavros_msgs::mavlink::convert(wire, out)) return std::nullopt;
    return out;
  }

private:
  uint8_t system_, component_;
  mavlink::mavlink_status_t status_{};
};
}  // namespace usv_px4_hitl
