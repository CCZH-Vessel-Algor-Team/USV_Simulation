// Copyright 2026 CCZH Vessel Algorithm Team
// Licensed under the Apache License, Version 2.0.
#pragma once
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <cstdint>
#include <memory>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

#include <mavros_msgs/mavlink_convert.hpp>
#include <rclcpp/rclcpp.hpp>

#include "usv_px4_hitl/HitlMavlinkInput.hh"

namespace usv_px4_hitl {

// Local UDP transport between the HITL ROS raw-MAVLink endpoints and
// mavlink-routerd. mavlink-routerd (not this node) owns the FCU USB serial
// interface. Sensor frames can only be HIL_GPS/HIL_SENSOR from the configured
// simulator source; only heartbeat/actuator-control frames from the configured
// FCU are forwarded back to ROS. No message is cached or retried.
class HitlMavlinkBridge : public rclcpp::Node {
public:
  explicit HitlMavlinkBridge(const rclcpp::NodeOptions &options = rclcpp::NodeOptions())
  : Node("hitl_mavlink_bridge", options), systemClock_(RCL_SYSTEM_TIME)
  {
    const bool enabled = StartupParameter("enable_output", false);
    const auto sinkTopic = StartupParameter("mavlink_sink_topic", std::string{});
    const auto sourceTopic = StartupParameter("mavlink_source_topic", std::string{});
    const auto routerHost = StartupParameter("router_host", std::string{});
    const auto bindHost = StartupParameter("bind_host", std::string{"127.0.0.1"});
    const int routerPort = StartupParameter("router_port", -1);
    const int bindPort = StartupParameter("bind_port", 0);
    const int sensorSystem = StartupParameter("allowed_sensor_system", 0);
    const int sensorComponent = StartupParameter("allowed_sensor_component", 0);
    const int fcuSystem = StartupParameter("fcu_system", 0);
    const int fcuComponent = StartupParameter("fcu_component", 0);
    if (!enabled) {
      RCLCPP_INFO(get_logger(), "HITL MAVLink bridge disabled");
      return;
    }
    if (!Absolute(sinkTopic) || !Absolute(sourceTopic) || sinkTopic == sourceTopic ||
      routerHost != "127.0.0.1" || bindHost != "127.0.0.1" ||
      routerPort < 1 || routerPort > 65535 || bindPort < 0 || bindPort > 65535 ||
      sensorSystem < 1 || sensorSystem > 255 || sensorComponent < 1 || sensorComponent > 255 ||
      fcuSystem < 1 || fcuSystem > 255 || fcuComponent < 1 || fcuComponent > 255 ||
      get_parameter("use_sim_time").as_bool()) {
      throw std::invalid_argument(
        "HITL bridge needs loopback router, explicit ROS raw topics, IDs and system time");
    }
    routerPort_ = static_cast<uint16_t>(routerPort);
    sensorSystem_ = static_cast<uint8_t>(sensorSystem);
    sensorComponent_ = static_cast<uint8_t>(sensorComponent);
    fcuSystem_ = static_cast<uint8_t>(fcuSystem);
    fcuComponent_ = static_cast<uint8_t>(fcuComponent);
    routerAddress_.sin_family = AF_INET;
    routerAddress_.sin_port = htons(routerPort_);
    if (inet_pton(AF_INET, "127.0.0.1", &routerAddress_.sin_addr) != 1)
      throw std::runtime_error("failed to encode router loopback address");
    socketFd_ = socket(AF_INET, SOCK_DGRAM, 0);
    if (socketFd_ < 0) throw std::runtime_error("failed to create HITL UDP socket");
    sockaddr_in local{};
    local.sin_family = AF_INET;
    local.sin_port = htons(static_cast<uint16_t>(bindPort));
    local.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (bind(socketFd_, reinterpret_cast<sockaddr *>(&local), sizeof(local)) < 0 ||
      fcntl(socketFd_, F_SETFL, O_NONBLOCK) < 0) {
      const auto error = errno;
      ::close(socketFd_);
      socketFd_ = -1;
      throw std::runtime_error("failed to bind/nonblock HITL UDP socket: " + std::to_string(error));
    }
    sinkSub_ = create_subscription<mavros_msgs::msg::Mavlink>(
      sinkTopic, rclcpp::QoS(100).best_effort().durability_volatile(),
      [this](mavros_msgs::msg::Mavlink::ConstSharedPtr message) {OnSink(*message);});
    sourcePub_ = create_publisher<mavros_msgs::msg::Mavlink>(
      sourceTopic, rclcpp::QoS(100).best_effort().durability_volatile());
    timer_ = create_wall_timer(std::chrono::milliseconds(2), [this]() {DrainRouter();});
    RCLCPP_INFO(get_logger(),
      "HITL raw MAVLink bridge: %s -> UDP 127.0.0.1:%u; UDP -> %s; no serial ownership here",
      sinkTopic.c_str(), static_cast<unsigned>(routerPort_), sourceTopic.c_str());
  }

  ~HitlMavlinkBridge() override
  {
    if (socketFd_ >= 0) ::close(socketFd_);
  }

private:
  template<typename T>
  T StartupParameter(const std::string &name, const T &value)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    return declare_parameter<T>(name, value, descriptor);
  }

  static bool Absolute(const std::string &topic)
  {
    return topic.size() > 1 && topic.front() == '/';
  }

  void OnSink(const mavros_msgs::msg::Mavlink &message)
  {
    if (message.framing_status != mavros_msgs::msg::Mavlink::FRAMING_OK ||
      message.sysid != sensorSystem_ || message.compid != sensorComponent_ ||
      (message.msgid != mavlink::common::msg::HIL_SENSOR::MSG_ID &&
       message.msgid != mavlink::common::msg::HIL_GPS::MSG_ID)) {
      ++rejectedOut_;
      return;
    }
    if (message.msgid == mavlink::common::msg::HIL_SENSOR::MSG_ID) {
      mavlink::common::msg::HIL_SENSOR decoded{};
      if (!DecodeHitlMavlink(message, decoded)) {
        ++rejectedOut_;
        return;
      }
    } else {
      mavlink::common::msg::HIL_GPS decoded{};
      if (!DecodeHitlMavlink(message, decoded)) {
        ++rejectedOut_;
        return;
      }
    }
    mavlink::mavlink_message_t wire{};
    if (!mavros_msgs::mavlink::convert(message, wire)) {
      ++rejectedOut_;
      return;
    }
    std::array<uint8_t, MAVLINK_MAX_PACKET_LEN> bytes{};
    const auto length = mavlink::mavlink_msg_to_send_buffer(bytes.data(), &wire);
    if (length == 0 || length > bytes.size()) {
      ++rejectedOut_;
      return;
    }
    const auto sent = sendto(socketFd_, bytes.data(), length, 0,
      reinterpret_cast<const sockaddr *>(&routerAddress_), sizeof(routerAddress_));
    if (sent != static_cast<ssize_t>(length)) {
      ++sendErrors_;
      return;
    }
    ++sentOut_;
  }

  void DrainRouter()
  {
    if (socketFd_ < 0) return;
    for (unsigned batch = 0; batch < 128; ++batch) {
      std::array<uint8_t, 2048> bytes{};
      sockaddr_in source{};
      socklen_t sourceLength = sizeof(source);
      const auto received = recvfrom(socketFd_, bytes.data(), bytes.size(), 0,
        reinterpret_cast<sockaddr *>(&source), &sourceLength);
      if (received < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK) break;
        ++receiveErrors_;
        break;
      }
      if (received == 0) continue;
      if (source.sin_family != AF_INET || source.sin_addr.s_addr != htonl(INADDR_LOOPBACK) ||
        source.sin_port != htons(routerPort_)) {
        ++rejectedIn_;
        continue;
      }
      ParseIncoming(bytes.data(), static_cast<size_t>(received));
    }
  }

  void ParseIncoming(const uint8_t *data, size_t length)
  {
    receiveBytes_.insert(receiveBytes_.end(), data, data + length);
    while (receiveBytes_.size() >= 2) {
      auto &bytes = receiveBytes_;
      if (bytes[0] != MAVLINK_STX && bytes[0] != MAVLINK_STX_MAVLINK1) {
        ++rejectedIn_;
        bytes.erase(bytes.begin());
        continue;
      }
      const bool v2 = bytes[0] == MAVLINK_STX;
      const size_t header = v2 ? 10 : 6;
      if (bytes.size() < header) return;
      const size_t payloadLength = bytes[1];
      const uint8_t incompat = v2 ? bytes[2] : 0;
      if (v2 && (incompat & ~MAVLINK_IFLAG_SIGNED)) {
        ++rejectedIn_;
        bytes.erase(bytes.begin());
        continue;
      }
      const bool signedFrame = v2 && (incompat & MAVLINK_IFLAG_SIGNED);
      const size_t total = header + payloadLength + 2 + (signedFrame ? 13 : 0);
      if (bytes.size() < total) return;
      const uint32_t msgid = v2
        ? static_cast<uint32_t>(bytes[7]) | (static_cast<uint32_t>(bytes[8]) << 8) |
          (static_cast<uint32_t>(bytes[9]) << 16)
        : bytes[5];
      uint8_t crcExtra = 0;
      if (msgid == mavlink::minimal::msg::HEARTBEAT::MSG_ID) {
        crcExtra = mavlink::minimal::msg::HEARTBEAT::CRC_EXTRA;
      } else if (msgid == mavlink::common::msg::HIL_ACTUATOR_CONTROLS::MSG_ID) {
        crcExtra = mavlink::common::msg::HIL_ACTUATOR_CONTROLS::CRC_EXTRA;
      } else {
        ++rejectedIn_;
        bytes.erase(bytes.begin(), bytes.begin() + static_cast<std::ptrdiff_t>(total));
        continue;
      }
      const auto crcFromFrame = static_cast<uint16_t>(
        bytes[header + payloadLength] | (bytes[header + payloadLength + 1] << 8));
      auto crc = mavlink::crc_calculate(bytes.data() + 1, header - 1 + payloadLength);
      mavlink::crc_accumulate(crcExtra, &crc);
      const uint8_t sysid = v2 ? bytes[5] : bytes[3];
      const uint8_t compid = v2 ? bytes[6] : bytes[4];
      if (crc != crcFromFrame || bytes[header + payloadLength] != (crc & 0xff) ||
        bytes[header + payloadLength + 1] != (crc >> 8)) {
        ++rejectedIn_;
        bytes.erase(bytes.begin());
        continue;
      }
      if (sysid != fcuSystem_ || compid != fcuComponent_) {
        ++rejectedIn_;
        bytes.erase(bytes.begin(), bytes.begin() + static_cast<std::ptrdiff_t>(total));
        continue;
      }
      mavros_msgs::msg::Mavlink output{};
      output.magic = bytes[0];
      output.len = static_cast<uint8_t>(payloadLength);
      output.incompat_flags = incompat;
      output.compat_flags = v2 ? bytes[3] : 0;
      output.seq = v2 ? bytes[4] : bytes[2];
      output.sysid = sysid;
      output.compid = compid;
      output.msgid = msgid;
      const size_t payload64Length = (payloadLength + 7) / 8;
      std::array<uint64_t, 33> payload64{};
      std::memcpy(payload64.data(), bytes.data() + header, payloadLength);
      for (size_t i = 0; i < payload64Length; ++i) output.payload64.push_back(payload64[i]);
      output.checksum = crcFromFrame;
      if (signedFrame) {
        output.signature.assign(bytes.begin() + static_cast<std::ptrdiff_t>(header + payloadLength + 2),
          bytes.begin() + static_cast<std::ptrdiff_t>(total));
      }
      output.header.stamp = systemClock_.now();
      output.framing_status = mavros_msgs::msg::Mavlink::FRAMING_OK;
      sourcePub_->publish(output);
      ++receivedIn_;
      bytes.erase(bytes.begin(), bytes.begin() + static_cast<std::ptrdiff_t>(total));
    }
  }

  int socketFd_{-1};
  uint16_t routerPort_{0};
  uint8_t sensorSystem_{0}, sensorComponent_{0}, fcuSystem_{0}, fcuComponent_{0};
  sockaddr_in routerAddress_{};
  rclcpp::Clock systemClock_;
  rclcpp::Subscription<mavros_msgs::msg::Mavlink>::SharedPtr sinkSub_;
  rclcpp::Publisher<mavros_msgs::msg::Mavlink>::SharedPtr sourcePub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::vector<uint8_t> receiveBytes_;
  uint64_t sentOut_{0}, rejectedOut_{0}, receivedIn_{0}, rejectedIn_{0};
  uint64_t sendErrors_{0}, receiveErrors_{0};
};
}  // namespace usv_px4_hitl
