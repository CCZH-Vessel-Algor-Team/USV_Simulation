// Copyright 2026 CCZH Vessel Algorithm Team
// Licensed under the Apache License, Version 2.0.
#pragma once
#include <chrono>
#include <memory>
#include <string>
#include <rclcpp/rclcpp.hpp>
#include "usv_px4_hitl/HitlActuatorStream.hh"
#include "usv_px4_hitl/HitlMavlinkInput.hh"
#include "usv_px4_hitl/msg/hitl_actuator_state.hpp"
#include "usv_px4_hitl/msg/hitl_guard_state.hpp"
#include "usv_px4_hitl/msg/hitl_thrust_command.hpp"

namespace usv_px4_hitl {

// Receive-only with respect to the FCU. The sole command output is the private
// simulation gate topic. No service clients, serial/network connections,
// MAVLink publishers, automatic authorization, or cached-output refresh timer.
class HitlActuatorAdapter : public rclcpp::Node {
public:
  explicit HitlActuatorAdapter(const rclcpp::NodeOptions &options = rclcpp::NodeOptions())
  : Node("hitl_actuator_adapter", options), guardFresh_(std::chrono::milliseconds(100))
  {
    const bool enabled = StartupParameter("enable_output", false);
    const auto input = StartupParameter("mavlink_source_topic", std::string{});
    const auto guard = StartupParameter("guard_state_topic", std::string{});
    const auto output = StartupParameter("command_topic", std::string{});
    const auto system = StartupParameter("fcu_system", 0);
    const auto component = StartupParameter("fcu_component", 0);
    const auto left = StartupParameter("left_channel", -1);
    const auto right = StartupParameter("right_channel", -1);
    const auto leftSign = StartupParameter("left_sign", 0);
    const auto rightSign = StartupParameter("right_sign", 0);
    const auto gapMs = StartupParameter("max_gap_ms", 200);
    const auto driftMs = StartupParameter("max_clock_drift_ms", 100);
    const auto guardMs = StartupParameter("guard_timeout_ms", 100);
    if (!enabled) {
      RCLCPP_INFO(get_logger(), "HIL actuator-to-simulation output disabled");
      return;
    }
    const std::string suffix = "/devices/hitl/command";
    if (!Absolute(input) || !Absolute(output) || !Absolute(guard) ||
      output.size() <= suffix.size() ||
      output.compare(output.size() - suffix.size(), suffix.size(), suffix) != 0 ||
      guard != output.substr(0, output.size() - 7) + "state" ||
      input == output || input == guard || system < 1 || system > 255 ||
      component < 1 || component > 255 || gapMs < 10 || gapMs > 200 ||
      driftMs < 0 || driftMs > 200 || guardMs < 20 || guardMs > 200 ||
      get_parameter("use_sim_time").as_bool())
      throw std::invalid_argument("explicit HIL actuator source, paired gate topics, IDs and bounded clocks required");
    stream_ = std::make_unique<HitlActuatorStream>(std::chrono::milliseconds(gapMs),
      std::chrono::milliseconds(driftMs), left, right, leftSign, rightSign);
    guardFresh_ = HitlFreshness(std::chrono::milliseconds(guardMs));
    system_ = static_cast<uint8_t>(system);
    component_ = static_cast<uint8_t>(component);
    instance_ = NewHitlInstanceId();
    startupEpoch_ = systemClock_.now().nanoseconds();
    commandPub_ = create_publisher<msg::HitlThrustCommand>(
      output, rclcpp::QoS(1).best_effort().durability_volatile());
    statePub_ = create_publisher<msg::HitlActuatorState>(
      output.substr(0, output.size() - 7) + "adapter_state",
      rclcpp::QoS(1).reliable().transient_local());
    guardSub_ = create_subscription<msg::HitlGuardState>(
      guard, rclcpp::QoS(1).reliable().transient_local(),
      [this](msg::HitlGuardState::ConstSharedPtr message) {OnGuard(*message);});
    inputSub_ = create_subscription<mavros_msgs::msg::Mavlink>(
      input, rclcpp::QoS(50).best_effort().durability_volatile(),
      [this](mavros_msgs::msg::Mavlink::ConstSharedPtr message) {OnFrame(*message);});
    timer_ = create_wall_timer(std::chrono::milliseconds(20), [this]() {
      Poll();
      msg::HitlActuatorState state;
      const auto now = Clock::now();
      state.header.stamp = systemClock_.now();
      state.instance_id = instance_;
      state.input_healthy = stream_->Healthy(systemClock_.now().nanoseconds(), now);
      state.faulted = stream_->Faulted();
      state.baseline_ready = session_.BaselineReady();
      state.bound = session_.Bound() != 0;
      state.session_id = session_.Bound();
      state.accepted_frames = accepted_;
      state.rejected_frames = rejected_;
      state.published_frames = published_;
      state.last_fcu_time_usec = stream_->LastUsec();
      state.reason = stream_->Faulted() ? stream_->Reason() : reason_;
      statePub_->publish(state);
    });
    RCLCPP_WARN(get_logger(),
      "HIL receive-only adapter: channels %d/%d signs %d/%d; mapping is an explicit operator choice",
      left, right, leftSign, rightSign);
  }

private:
  using Clock = HitlActuatorStream::Clock;
  template<typename T> T StartupParameter(const std::string &name, const T &value)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    return declare_parameter<T>(name, value, descriptor);
  }
  static bool Absolute(const std::string &topic) {return topic.size() > 1 && topic.front() == '/';}
  static int64_t Stamp(const builtin_interfaces::msg::Time &stamp)
  {
    return stamp.sec < 0 || stamp.nanosec >= 1000000000u ? -1 :
      static_cast<int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
  }
  void Invalidate(const std::string &reason, bool notify = true)
  {
    const auto previous = session_.Drop();
    reason_ = reason;
    if (previous && notify) {
      // A zero sequence is an INVALIDATION, not a renewed zero-thrust lease.
      // The gate latches off on it. If delivery/process termination loses it,
      // the independent Gazebo lease still expires without this process.
      msg::HitlThrustCommand command;
      command.header.stamp = systemClock_.now();
      command.session_id = previous;
      command.sequence = 0;
      commandPub_->publish(command);
    }
  }
  void Poll()
  {
    const auto now = Clock::now();
    const auto epoch = systemClock_.now().nanoseconds();
    stream_->Check(epoch, now);
    if (session_.Bound() && !stream_->Healthy(epoch, now))
      Invalidate(stream_->Reason());
    if (session_.Bound() && !guardFresh_.Healthy(epoch, now))
      Invalidate("guard state missing, stale or invalid");
  }
  void OnGuard(const msg::HitlGuardState &state)
  {
    Poll();
    const auto now = Clock::now();
    const auto epoch = systemClock_.now().nanoseconds();
    // A transient-local cached inactive state from BEFORE process startup is
    // not evidence that a subsequent authorization happened in this process.
    if (!guardSeen_ && Stamp(state.header.stamp) < startupEpoch_) {
      reason_ = "awaiting post-start guard baseline";
      return;
    }
    if (!guardFresh_.Observe(Stamp(state.header.stamp), epoch, now) ||
      (state.authorized && !state.session_id)) {
      guardFresh_.Invalidate();
      Invalidate("invalid or replayed guard state");
      return;
    }
    guardSeen_ = true;
    const bool ready = state.armed && state.hil && state.sensors_healthy &&
      state.sim_advancing && state.physics_ready;
    if (state.authorized && !ready) Invalidate("authorized guard reports unready conditions");
    if (session_.Bound() && (!state.authorized || !ready ||
      session_.Bound() != state.session_id))
      Invalidate("guard revoked, changed or became unready", state.authorized);
    session_.Observe(state.authorized, state.session_id, ready);
    guardStamp_ = Stamp(state.header.stamp);
    if (!state.authorized) reason_ = "inactive guard observed; awaiting a NEW explicit session";
  }
  void OnFrame(const mavros_msgs::msg::Mavlink &message)
  {
    using Wire = mavlink::common::msg::HIL_ACTUATOR_CONTROLS;
    if (message.msgid != Wire::MSG_ID || message.sysid != system_ ||
      message.compid != component_) return;
    Poll();
    Wire wire{};
    if (!DecodeHitlMavlink(message, wire)) {
      ++rejected_;
      stream_->Fault("invalid actuator MAVLink frame or CRC");
      Invalidate(stream_->Reason());
      return;
    }
    const auto now = Clock::now();
    const auto epoch = systemClock_.now().nanoseconds();
    HitlActuatorFrame frame{wire.time_usec, wire.flags, wire.mode, wire.controls};
    const auto sample = stream_->Observe(frame, Stamp(message.header.stamp), epoch, now);
    if (!sample) {
      ++rejected_;
      Invalidate(stream_->Reason());
      return;
    }
    ++accepted_;
    if (!guardFresh_.Healthy(epoch, now)) {
      Invalidate("awaiting fresh guard state");
      return;
    }
    const bool alreadyBound = session_.Bound() != 0;
    if (!session_.Bind()) {
      reason_ = "awaiting inactive baseline and a NEW explicit session";
      return;
    }
    if (!alreadyBound) bindAfter_ = guardStamp_;
    if (sample->stampNs < bindAfter_) return;  // Never carry pre-session output forward.
    msg::HitlThrustCommand command;
    command.header.stamp = rclcpp::Time(sample->stampNs, RCL_SYSTEM_TIME);
    command.session_id = session_.Bound();
    command.sequence = session_.NextSequence();
    command.left = sample->left; command.right = sample->right;
    commandPub_->publish(command);
    ++published_;
    reason_ = "forwarding NEW FCU samples only";
  }

  std::unique_ptr<HitlActuatorStream> stream_;
  HitlActuatorSession session_;
  HitlFreshness guardFresh_;
  rclcpp::Clock systemClock_{RCL_SYSTEM_TIME};
  uint8_t system_{0}, component_{0};
  uint64_t instance_{0}, accepted_{0}, rejected_{0}, published_{0};
  int64_t guardStamp_{0}, bindAfter_{0}, startupEpoch_{0};
  bool guardSeen_{false};
  std::string reason_{"awaiting inactive guard baseline"};
  rclcpp::Publisher<msg::HitlThrustCommand>::SharedPtr commandPub_;
  rclcpp::Publisher<msg::HitlActuatorState>::SharedPtr statePub_;
  rclcpp::Subscription<msg::HitlGuardState>::SharedPtr guardSub_;
  rclcpp::Subscription<mavros_msgs::msg::Mavlink>::SharedPtr inputSub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace usv_px4_hitl
