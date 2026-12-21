// Copyright 2026 CCZH Vessel Algorithm Team
// Licensed under the Apache License, Version 2.0.
#pragma once
#include <array>
#include <cstdint>
#include <mavros_msgs/mavlink_convert.hpp>

namespace usv_px4_hitl {

// Decode a known type from MAVROS raw input, including an independent CRC
// check. Source filtering is the caller's responsibility. This is not message
// authentication, and does not verify a signed frame's cryptographic signature.
template<typename Message>
bool DecodeHitlMavlink(const mavros_msgs::msg::Mavlink &input, Message &output)
{
  const bool v2 = input.magic == 0xfd;
  const bool signedFrame = (input.incompat_flags & 1u) != 0;
  if (input.msgid != Message::MSG_ID ||
    input.framing_status != mavros_msgs::msg::Mavlink::FRAMING_OK ||
    (!v2 && input.magic != 0xfe) || input.len == 0 || input.len > Message::LENGTH ||
    (!v2 && input.len != Message::MIN_LENGTH) ||
    input.payload64.size() != (static_cast<size_t>(input.len) + 7) / 8 ||
    (input.incompat_flags & ~1u) || (!v2 && input.incompat_flags) ||
    input.signature.size() != (signedFrame ? 13u : 0u)) return false;
  mavlink::mavlink_message_t wire{};
  if (!mavros_msgs::mavlink::convert(input, wire)) return false;
  std::array<uint8_t, MAVLINK_MAX_PACKET_LEN> bytes{};
  mavlink::mavlink_msg_to_send_buffer(bytes.data(), &wire);
  const size_t headerLength = v2 ? 10 : 6;
  auto crc = mavlink::crc_calculate(bytes.data() + 1, headerLength - 1 + wire.len);
  mavlink::crc_accumulate(Message::CRC_EXTRA, &crc);
  if (crc != wire.checksum) return false;
  mavlink::MsgMap map(wire);
  output.deserialize(map);
  return true;
}
}  // namespace usv_px4_hitl
