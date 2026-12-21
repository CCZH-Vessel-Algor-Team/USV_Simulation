// Copyright 2026 CCZH Vessel Algorithm Team
// Licensed under the Apache License, Version 2.0.
#pragma once
#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <string>

#include <mavros_msgs/mavlink_convert.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sdf/Element.hh>
#include "usv_px4_hitl/HitlFreshness.hh"
#include "usv_px4_hitl/HitlLeaseGuard.hh"
#include "usv_px4_hitl/HitlMavlinkInput.hh"
#include "usv_px4_hitl/msg/hitl_guard_state.hpp"
#include "usv_px4_hitl/msg/hitl_sensor_health.hpp"
#include "usv_px4_hitl/msg/hitl_thrust_command.hpp"
#include "usv_px4_hitl/srv/set_hitl_session.hpp"

namespace usv_px4_hitl {

struct HitlGuardConfig {
  bool enabled{false};
  int domain{62}, system{1}, component{1};
  int commandMs{200}, heartbeatMs{1500}, sensorMs{200};
  std::string mavlinkTopic, healthTopic;

  static int Integer(const std::shared_ptr<const sdf::Element> &sdf,
    const std::string &name, int fallback)
  {
    if (!sdf->HasElement(name)) return fallback;
    const auto text = sdf->Get<std::string>(name);
    if (text.empty() || text.find_first_not_of("0123456789") != std::string::npos)
      throw std::invalid_argument(name + " must be an unsigned decimal integer");
    const auto value = std::stoull(text);
    if (value > static_cast<uint64_t>(std::numeric_limits<int>::max()))
      throw std::invalid_argument(name + " is out of range");
    return static_cast<int>(value);
  }

  static HitlGuardConfig Read(const std::shared_ptr<const sdf::Element> &sdf)
  {
    HitlGuardConfig c;
    const auto enabled = sdf->Get<std::string>("hitl_guard_enabled", "false").first;
    if (enabled != "true" && enabled != "True" && enabled != "1" &&
      enabled != "false" && enabled != "False" && enabled != "0")
      throw std::invalid_argument("hitl_guard_enabled must be a boolean");
    c.enabled = enabled == "true" || enabled == "True" || enabled == "1";
    if (!c.enabled) return c;
    // No default topic: enabling without explicitly wiring the independent
    // inputs must fail closed, never fall back to the legacy thrust path.
    c.mavlinkTopic = sdf->Get<std::string>("hitl_mavlink_source", "").first;
    c.healthTopic = sdf->Get<std::string>("hitl_sensor_health", "").first;
    c.domain = Integer(sdf, "hitl_ros_domain", c.domain);
    c.system = Integer(sdf, "hitl_fcu_system", c.system);
    c.component = Integer(sdf, "hitl_fcu_component", c.component);
    c.commandMs = Integer(sdf, "hitl_command_timeout_ms", c.commandMs);
    c.heartbeatMs = Integer(sdf, "hitl_heartbeat_timeout_ms", c.heartbeatMs);
    c.sensorMs = Integer(sdf, "hitl_sensor_timeout_ms", c.sensorMs);
    if (c.mavlinkTopic.size() < 2 || c.mavlinkTopic.front() != '/' ||
      c.healthTopic.size() < 2 || c.healthTopic.front() != '/' ||
      c.healthTopic == c.mavlinkTopic || c.domain < 0 || c.domain > 232 ||
      c.system < 1 || c.system > 255 || c.component < 1 || c.component > 255 ||
      c.commandMs < 10 || c.commandMs > 1000 ||
      c.heartbeatMs < 100 || c.heartbeatMs > 5000 ||
      c.sensorMs < 10 || c.sensorMs > 1000)
      throw std::invalid_argument("invalid HITL guard wiring, IDs, domain or timeouts");
    return c;
  }
};

// Gazebo owns this gate. Its callbacks take the same mutex as physics. All
// methods called by ThrusterTilt require that mutex to already be held.
// This class only receives data and controls simulated forces; no MAVLink
// publisher, FCU connection, arm command or automatic session authorization.
class HitlThrusterGate {
public:
  using Clock = HitlLeaseGuard::Clock;
  using Output = HitlLeaseGuard::Output;
  using SetSession = srv::SetHitlSession;

  HitlThrusterGate(const HitlGuardConfig &config, rclcpp::Node::SharedPtr node,
    std::mutex &mutex)
  : config_(config), node_(std::move(node)), mutex_(mutex),
    guard_(std::chrono::milliseconds(config.commandMs), 2350.0),
    heartbeat_(std::chrono::milliseconds(config.heartbeatMs)),
    health_(std::chrono::milliseconds(config.sensorMs)),
    commandStamp_(std::chrono::milliseconds(config.commandMs)),
    generation_(NewHitlInstanceId())
  {
    const auto bestEffort = rclcpp::QoS(10).best_effort().durability_volatile();
    heartbeatSub_ = node_->create_subscription<mavros_msgs::msg::Mavlink>(
      config.mavlinkTopic, bestEffort,
      [this](mavros_msgs::msg::Mavlink::ConstSharedPtr message) {
        std::lock_guard<std::mutex> lock(mutex_);
        OnHeartbeat(*message);
      });
    healthSub_ = node_->create_subscription<msg::HitlSensorHealth>(
      config.healthTopic, bestEffort,
      [this](msg::HitlSensorHealth::ConstSharedPtr message) {
        std::lock_guard<std::mutex> lock(mutex_);
        OnHealth(*message);
      });
    commandSub_ = node_->create_subscription<msg::HitlThrustCommand>(
      "hitl/command", rclcpp::QoS(1).best_effort().durability_volatile(),
      [this](msg::HitlThrustCommand::ConstSharedPtr message) {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto now = Clock::now();
        Poll(now);
        if (!guard_.Authorized()) return;
        if (!commandStamp_.Observe(Stamp(message->header.stamp), systemClock_.now().nanoseconds(), now) ||
          !guard_.Accept(message->session_id, message->sequence, message->left, message->right,
            armed_, hil_, SensorsHealthy(now), Advancing(now), now)) {
          ++generation_;  // Accept may have already revoked the pure guard.
          Revoke("invalid, stale or replayed thrust command");
        } else {
          commandSeen_ = true;
          reason_ = "active";
        }
      });
    statePub_ = node_->create_publisher<msg::HitlGuardState>(
      "hitl/state", rclcpp::QoS(1).reliable().transient_local());
    sessionService_ = node_->create_service<SetSession>("hitl/session",
      [this](const std::shared_ptr<SetSession::Request> request,
        std::shared_ptr<SetSession::Response> response) {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto now = Clock::now();
        Poll(now);
        if (!request->authorize) {
          Revoke("explicitly revoked");
          ++generation_;
          response->success = true;
        } else if (request->authorization_generation != generation_) {
          response->message = "stale authorization generation; read current hitl/state";
        } else if (guard_.Authorized()) {
          response->message = "already authorized; this call cannot renew a lease";
        } else if (!HeartbeatHealthy(now) || !armed_ || !hil_ ||
          !SensorsHealthy(now) || !Advancing(now) || !physicsReady_) {
          response->message = "requires fresh armed+HIL, sensors, advancing simulation and physics feedback";
        } else {
          session_ = generation_++;
          response->success = guard_.Authorize(session_, now);
          commandStamp_.Reset();
          commandSeen_ = false;
          reason_ = "authorized; awaiting fresh paired command";
        }
        response->session_id = session_;
        if (response->message.empty()) response->message = reason_;
      });
  }

  Output Step(std::chrono::steady_clock::duration simTime,
    std::chrono::steady_clock::duration dt, bool paused, bool physicsReady)
  {
    const auto now = Clock::now();
    const bool stalled = stepSeen_ && (now < stepReceipt_ ||
      now - stepReceipt_ >= std::chrono::milliseconds(config_.commandMs));
    const bool forward = stepSeen_ && simTime > simTime_ && dt > Clock::duration::zero();
    simTime_ = simTime; stepReceipt_ = now; stepSeen_ = true;
    advancing_ = !paused && forward && !stalled;
    physicsReady_ = physicsReady;
    return Poll(now);
  }
  bool Authorized() const {return guard_.Authorized();}

  void Reset()
  {
    Revoke("simulation reset");
    ++generation_;
    stepSeen_ = advancing_ = physicsReady_ = false;
  }

  Output Poll(Clock::time_point now = Clock::now())
  {
    if (guard_.Authorized()) {
      if (!HeartbeatHealthy(now)) Revoke("FCU heartbeat missing, stale or invalid");
      else if (!armed_ || !hil_) Revoke("FCU is not armed in HIL mode");
      else if (!SensorsHealthy(now)) Revoke("sensor adapter unhealthy, stale or restarted");
      else if (!Advancing(now)) Revoke("simulation paused, stalled or rewound");
      else if (!physicsReady_) Revoke("propeller/tilt physics feedback unavailable");
      else if (commandSeen_ && !commandStamp_.Healthy(systemClock_.now().nanoseconds(), now))
        Revoke("paired command production timestamp expired");
    }
    const bool wasAuthorized = guard_.Authorized();
    const auto output = guard_.Get(now, armed_, hil_, SensorsHealthy(now), Advancing(now));
    if (wasAuthorized && !guard_.Authorized()) {
      ++generation_;
      reason_ = "paired thrust lease expired";
    }
    return output;
  }

  void PublishState()
  {
    const auto now = Clock::now();
    const auto output = Poll(now);
    msg::HitlGuardState state;
    state.header.stamp = systemClock_.now();
    state.authorization_generation = generation_;
    state.session_id = session_;
    state.authorized = guard_.Authorized();
    state.armed = HeartbeatHealthy(now) && armed_;
    state.hil = HeartbeatHealthy(now) && hil_;
    state.sensors_healthy = SensorsHealthy(now);
    state.sim_advancing = Advancing(now);
    state.physics_ready = physicsReady_;
    state.sim_time_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(simTime_).count();
    state.left_force = output.left; state.right_force = output.right;
    state.reason = reason_;
    statePub_->publish(state);
  }

private:
  static int64_t Stamp(const builtin_interfaces::msg::Time &stamp)
  {
    return stamp.sec < 0 || stamp.nanosec >= 1000000000u ? -1 :
      static_cast<int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
  }
  bool HeartbeatHealthy(Clock::time_point now)
  {
    return heartbeat_.Healthy(systemClock_.now().nanoseconds(), now);
  }
  bool SensorsHealthy(Clock::time_point now)
  {
    return sensorsHealthy_ && health_.Healthy(systemClock_.now().nanoseconds(), now);
  }
  bool Advancing(Clock::time_point now) const
  {
    return advancing_ && stepSeen_ && now >= stepReceipt_ &&
      now - stepReceipt_ < std::chrono::milliseconds(config_.commandMs);
  }
  void Revoke(const std::string &reason)
  {
    // A successful authorization consumes one challenge; a fault consumes the
    // next so a queued/retried service request cannot reauthorize on recovery.
    if (guard_.Authorized()) ++generation_;
    guard_.Revoke();
    reason_ = reason;
  }
  void OnHeartbeat(const mavros_msgs::msg::Mavlink &message)
  {
    if (message.msgid != mavlink::minimal::msg::HEARTBEAT::MSG_ID ||
      message.sysid != config_.system || message.compid != config_.component) return;
    const auto now = Clock::now();
    Poll(now);  // Check gaps BEFORE a returning packet can refresh its stream.
    mavlink::minimal::msg::HEARTBEAT heartbeat{};
    if (!DecodeHitlMavlink(message, heartbeat) || !heartbeat_.Observe(Stamp(message.header.stamp),
      systemClock_.now().nanoseconds(), now)) {
      heartbeat_.Invalidate();
      Revoke("invalid or replayed FCU heartbeat");
      return;
    }
    armed_ = (heartbeat.base_mode & 128u) != 0;
    hil_ = (heartbeat.base_mode & 32u) != 0;
    if (heartbeat.autopilot != 12 || heartbeat.type != 10) {
      heartbeat_.Invalidate();
      Revoke("unexpected FCU autopilot or vehicle type");
    }
    Poll(now);
  }
  void OnHealth(const msg::HitlSensorHealth &message)
  {
    const auto now = Clock::now();
    Poll(now);
    if (message.instance_id != sensorInstance_) {
      Revoke("sensor adapter instance changed");
      health_.Reset(); sensorSequence_ = 0;
      sensorInstance_ = message.instance_id;
    }
    const bool valid = message.instance_id != 0 && message.sequence > sensorSequence_ &&
      health_.Observe(Stamp(message.header.stamp), systemClock_.now().nanoseconds(), now);
    sensorsHealthy_ = valid && message.healthy;
    if (valid) sensorSequence_ = message.sequence;
    if (!sensorsHealthy_) Revoke("invalid, replayed or unhealthy sensor report");
  }

  HitlGuardConfig config_;
  rclcpp::Node::SharedPtr node_;
  std::mutex &mutex_;
  HitlLeaseGuard guard_;
  HitlFreshness heartbeat_, health_, commandStamp_;
  rclcpp::Clock systemClock_{RCL_SYSTEM_TIME};
  uint64_t generation_, session_{0}, sensorInstance_{0}, sensorSequence_{0};
  bool armed_{false}, hil_{false}, sensorsHealthy_{false};
  bool commandSeen_{false};
  bool stepSeen_{false}, advancing_{false}, physicsReady_{false};
  Clock::time_point stepReceipt_{};
  Clock::duration simTime_{};
  std::string reason_{"awaiting explicit authorization"};
  rclcpp::Subscription<mavros_msgs::msg::Mavlink>::SharedPtr heartbeatSub_;
  rclcpp::Subscription<msg::HitlSensorHealth>::SharedPtr healthSub_;
  rclcpp::Subscription<msg::HitlThrustCommand>::SharedPtr commandSub_;
  rclcpp::Publisher<msg::HitlGuardState>::SharedPtr statePub_;
  rclcpp::Service<SetSession>::SharedPtr sessionService_;
};
}  // namespace usv_px4_hitl
