// Copyright 2026 CCZH Vessel Algorithm Team
// Licensed under the Apache License, Version 2.0.
#pragma once
#include <cstdint>
#include <optional>
#include <mavros_msgs/mavlink_convert.hpp>
#include "usv_px4_hitl/HitlGpsEncoding.hh"

namespace usv_px4_hitl {
// No connection is opened. DOP vs PX4 accuracy interpretation must be validated.
class HitlGpsMavlink {
public:
  HitlGpsMavlink(uint8_t system, uint8_t component) : system_(system), component_(component) {}
  std::optional<mavros_msgs::msg::Mavlink> Encode(
    const HitlGpsMeasurement &measurement, uint64_t timeUsec, uint8_t fixType,
    uint16_t hdopCenti, uint16_t vdopCenti, uint8_t satellites)
  {
    const auto f = EncodeHitlGps(measurement);
    if (!f || !system_ || !component_ || !timeUsec || fixType > 6) return std::nullopt;
    mavlink::common::msg::HIL_GPS gps{};
    gps.time_usec = timeUsec; gps.fix_type = fixType;
    gps.lat = f->latitude; gps.lon = f->longitude; gps.alt = f->altitude;
    gps.eph = hdopCenti; gps.epv = vdopCenti; gps.vel = f->speed;
    gps.vn = f->north; gps.ve = f->east; gps.vd = f->down; gps.cog = f->course;
    gps.satellites_visible = satellites; gps.id = 0; gps.yaw = 0;
    mavlink::mavlink_message_t wire{};
    mavlink::MsgMap map(wire);
    gps.serialize(map);
    const auto info = gps.get_message_info();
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
