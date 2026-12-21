// Copyright 2026 CCZH Vessel Algorithm Team
// Licensed under the Apache License, Version 2.0.
#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>
#include <gz/math/Quaternion.hh>
#include <gz/msgs/fluid_pressure.pb.h>
#include <gz/msgs/imu.pb.h>
#include <gz/msgs/magnetometer.pb.h>
#include <gz/msgs/navsat.pb.h>
#include <gz/transport/Node.hh>
#include <rclcpp/rclcpp.hpp>
#include <mavros_msgs/msg/mavlink.hpp>
#include "usv_px4_hitl/HitlClockMapper.hh"
#include "usv_px4_hitl/HitlFreshness.hh"
#include "usv_px4_hitl/HitlGpsMavlink.hh"
#include "usv_px4_hitl/HitlSensorMavlink.hh"
#include "usv_px4_hitl/msg/hitl_sensor_health.hpp"

namespace usv_px4_hitl {

// Sensor-only adapter. This node never opens a serial port or sends arm/mode/
// actuator commands. Output is opt-in and the router topic must be explicit.
class HitlGpsAdapter : public rclcpp::Node {
public:
  explicit HitlGpsAdapter(const rclcpp::NodeOptions &options = rclcpp::NodeOptions())
  : Node("hitl_gps_adapter", options)
  {
    const bool enabled = StartupParameter("enable_output", false);
    const auto imu = StartupParameter("gazebo_imu_topic", std::string{});
    const auto mag = StartupParameter("gazebo_magnetometer_topic", std::string{});
    const auto baro = StartupParameter("gazebo_pressure_topic", std::string{});
    const auto imuRpy = StartupParameter("imu_to_body_rpy_rad", std::vector<double>{0, 0, 0});
    const auto magRpy = StartupParameter("mag_to_body_rpy_rad", std::vector<double>{0, 0, 0});
    const auto input = StartupParameter("gazebo_navsat_topic", std::string{});
    const auto output = StartupParameter("mavlink_sink_topic", std::string{});
    const auto sourceSystem = StartupParameter("source_system", 0);
    const auto sourceComponent = StartupParameter("source_component", 0);
    const auto altitudeOffset = StartupParameter("navsat_to_msl_offset_m",
      std::numeric_limits<double>::quiet_NaN());
    const auto fix = StartupParameter("fix_type", 3);
    const auto hdop = StartupParameter("eph_wire", 100);
    const auto vdop = StartupParameter("epv_wire", 100);
    const auto satellites = StartupParameter("satellites_visible", 10);
    const auto gapMs = StartupParameter("max_gap_ms", 500);
    const auto driftMs = StartupParameter("max_clock_drift_ms", 100);
    telemetryOnly_ = StartupParameter("telemetry_only", false);
    const auto healthTopic = StartupParameter("health_topic", std::string{});
    if (!enabled) {
      RCLCPP_INFO(get_logger(), "HIL sensor output disabled");
      return;
    }
    if (!AbsoluteTopic(input) || !AbsoluteTopic(output) ||
      sourceSystem < 1 || sourceSystem > 255 || sourceComponent < 1 || sourceComponent > 255 ||
      !std::isfinite(altitudeOffset) || fix < 0 || fix > 6 ||
      hdop < 0 || hdop > 65535 || vdop < 0 || vdop > 65535 ||
      satellites < 0 || satellites > 255 || gapMs <= 0 || driftMs < 0 ||
      get_parameter("use_sim_time").as_bool()) {
      throw std::invalid_argument("invalid HITL GPS configuration or use_sim_time=true");
    }
    altitudeOffset_ = altitudeOffset;
    fix_ = static_cast<uint8_t>(fix);
    hdop_ = static_cast<uint16_t>(hdop);
    vdop_ = static_cast<uint16_t>(vdop);
    satellites_ = static_cast<uint8_t>(satellites);
    encoder_ = std::make_unique<HitlGpsMavlink>(
      static_cast<uint8_t>(sourceSystem), static_cast<uint8_t>(sourceComponent));
    const auto gap = std::chrono::milliseconds(gapMs);
    const auto drift = std::chrono::milliseconds(driftMs);
    const auto clockPolicy = telemetryOnly_ ? HitlClockMapper::Policy::Telemetry :
      HitlClockMapper::Policy::Strict;
    mapper_ = std::make_unique<HitlClockMapper>(gap, drift, clockPolicy);
    publisher_ = create_publisher<mavros_msgs::msg::Mavlink>(
      output, rclcpp::QoS(100).best_effort().durability_volatile());
    if (!imu.empty() || !mag.empty() || !baro.empty()) {
      if (!AbsoluteTopic(imu) || !AbsoluteTopic(mag) ||
        !AbsoluteTopic(baro) || imu == mag || imu == baro || mag == baro || input == imu ||
        input == mag || input == baro) {
        throw std::invalid_argument("HIL_SENSOR needs four explicit topics and distinct Gazebo inputs");
      }
      imuToBody_ = MountRotation(imuRpy);
      magToBody_ = MountRotation(magRpy);
      imuClock_.emplace(gap, drift, clockPolicy);
      magneticClock_.emplace(gap, drift, clockPolicy);
      pressureClock_.emplace(gap, drift, clockPolicy);
      assembler_.emplace(gap);
      sensorEncoder_ = std::make_unique<HitlSensorMavlink>(
        static_cast<uint8_t>(sourceSystem), static_cast<uint8_t>(sourceComponent));
      if (!transport_.Subscribe(imu, &HitlGpsAdapter::OnImu, this) ||
        !transport_.Subscribe(mag, &HitlGpsAdapter::OnMagneticField, this) ||
        !transport_.Subscribe(baro, &HitlGpsAdapter::OnPressure, this)) {
        throw std::runtime_error("could not subscribe to Gazebo HIL_SENSOR topics");
      }
      RCLCPP_INFO(get_logger(), "raw HIL_SENSOR output enabled on %s", output.c_str());
    }
    if (!transport_.Subscribe(input, &HitlGpsAdapter::OnNavSat, this)) {
      throw std::runtime_error("could not subscribe to Gazebo NavSat topic");
    }
    if (!healthTopic.empty()) {
      if (!AbsoluteTopic(healthTopic) || !sensorEncoder_ ||
        healthTopic == output)
        throw std::invalid_argument("health_topic needs an explicit topic and complete HIL_SENSOR inputs");
      healthInstance_ = NewHitlInstanceId();
      healthPublisher_ = create_publisher<msg::HitlSensorHealth>(
        healthTopic, rclcpp::QoS(1).best_effort().durability_volatile());
      healthTimer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() {
        const auto entered = Clock::now();
        std::lock_guard<std::mutex> lock(mutex_);
        const auto now = Clock::now();
        WarnSlowSensorIo("health callback mutex", entered, now);
        msg::HitlSensorHealth report;
        report.header.stamp = systemClock_.now();
        report.instance_id = healthInstance_;
        report.sequence = ++healthSequence_;
        // Observation validates telemetry only; the independent propulsion guard
        // must never see a healthy report from this mode, even at real-time speed.
        report.healthy = !telemetryOnly_ && gpsValid_ && sensorsStarted_ && !sensorFault_ &&
          mapper_->Healthy(now) && imuClock_->Healthy(now) &&
          magneticClock_->Healthy(now) && pressureClock_->Healthy(now) &&
          assembler_->Healthy(now);
        const auto publishing = Clock::now();
        healthPublisher_->publish(report);
        WarnSlowSensorIo("sensor health ROS publication", publishing, Clock::now());
      });
    }
    if (telemetryOnly_) {
      RCLCPP_INFO(get_logger(),
        "HITL telemetry only: sensors publish independently; gaps and simulation drift are "
        "diagnostic; invalid samples are dropped; guard health is always false");
    }
    RCLCPP_WARN(get_logger(),
      "GPS output enabled: %s -> %s; verify altitude datum, source ID and isolation",
      input.c_str(), output.c_str());
  }

private:
  using Clock = HitlClockMapper::Clock;

  template<typename T>
  T StartupParameter(const std::string &name, const T &value)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    return declare_parameter<T>(name, value, descriptor);
  }

  static bool AbsoluteTopic(const std::string &topic)
  {
    return topic.size() > 1 && topic.front() == '/';
  }

  static gz::math::Quaterniond MountRotation(const std::vector<double> &rpy)
  {
    if (rpy.size() != 3 || !std::all_of(rpy.begin(), rpy.end(),
      [](double angle) {return std::isfinite(angle);}))
      throw std::invalid_argument("sensor mount rotation needs three finite RPY angles in radians");
    return gz::math::Quaterniond(rpy[0], rpy[1], rpy[2]);
  }

  static HitlSensorAssembler::Vec BodyVector(
    const gz::msgs::Vector3d &vector, const gz::math::Quaterniond &mount)
  {
    const auto rotated = mount.RotateVector(gz::math::Vector3d(vector.x(), vector.y(), vector.z()));
    return {rotated.X(), rotated.Y(), rotated.Z()};
  }

  std::optional<int64_t> MapTimestamp(
    const gz::msgs::Header &header, HitlClockMapper &mapper, Clock::time_point receipt,
    const char *source)
  {
    const auto &stamp = header.stamp();
    const bool valid = header.has_stamp() && stamp.sec() >= 0 && stamp.nsec() >= 0 &&
      stamp.nsec() < 1000000000 &&
      stamp.sec() <= (std::numeric_limits<int64_t>::max() - stamp.nsec()) / 1000000000LL;
    const int64_t simNs = valid ? stamp.sec() * 1000000000LL + stamp.nsec() : -1;
    const bool alreadyFaulted = mapper.Faulted();
    const auto mapped = mapper.Map(simNs, systemClock_.now().nanoseconds(), receipt);
    if (telemetryOnly_) {
      if (!mapped) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "%s sample dropped: %s", source, mapper.FailureReason());
      } else if (mapper.InputGapExceeded()) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "%s input resumed after %.3f ms", source, mapper.ArrivalGapNs() * 1e-6);
      }
      if (mapped && mapper.SimulationDriftExceeded()) {
        RCLCPP_WARN_ONCE(get_logger(),
          "%s simulation/receipt drift exceeds budget (%.3f ms); continuing telemetry only",
          source, mapper.SimulationDriftNs() * 1e-6);
      }
      return mapped;
    }
    if (!mapped && !alreadyFaulted) {
      RCLCPP_ERROR(get_logger(),
        "%s clock rejected: %s; sample_delta_ms=%.3f receipt_gap_ms=%.3f "
        "sim_drift_ms=%.3f system_drift_ms=%.3f (thresholds unchanged)",
        source, mapper.FailureReason(), mapper.SampleDeltaNs() * 1e-6,
        mapper.ArrivalGapNs() * 1e-6, mapper.SimulationDriftNs() * 1e-6,
        mapper.SystemDriftNs() * 1e-6);
      // Match these steady-clock receipt/sample pairs with an independent
      // Gazebo subscriber; logs after this point cannot change the frozen trace.
      for (const auto &sample : mapper.TimingTrace()) {
        RCLCPP_ERROR(get_logger(),
          "clock trace: source=%s sample_ns=%lld receipt_mono_ns=%lld epoch_ns=%lld",
          source, static_cast<long long>(sample.simulationNs),
          static_cast<long long>(sample.receiptNs), static_cast<long long>(sample.epochNs));
      }
    }
    return mapped;
  }

  void OnNavSat(const gz::msgs::NavSat &msg)
  {
    const auto entered = Clock::now();
    std::lock_guard<std::mutex> lock(mutex_);
    const auto now = Clock::now();
    WarnSlowSensorIo("NavSat callback mutex", entered, now);
    const auto mapped = MapTimestamp(msg.header(), *mapper_, now, "NavSat");
    if (!mapped) {
      gpsValid_ = false;
      if (!telemetryOnly_) {
        RCLCPP_ERROR_ONCE(get_logger(),
          "GPS clock failed: output latched off until process restart");
      }
      return;
    }
    HitlGpsMeasurement measurement{msg.latitude_deg(), msg.longitude_deg(),
      msg.altitude() + altitudeOffset_, msg.velocity_north(), msg.velocity_east(),
      msg.velocity_up()};
    const auto packet = encoder_->Encode(measurement, static_cast<uint64_t>(*mapped / 1000),
      fix_, hdop_, vdop_, satellites_);
    if (!packet) {
      gpsValid_ = false;
      RCLCPP_ERROR_ONCE(get_logger(), "GPS measurement invalid; sample dropped");
      return;
    }
    auto output = *packet;
    output.header.stamp = rclcpp::Time(*mapped, RCL_SYSTEM_TIME);
    const auto publishing = Clock::now();
    publisher_->publish(output);
    WarnSlowSensorIo("HIL_GPS ROS publication", publishing, Clock::now());
    gpsValid_ = true;
  }

  void OnImu(const gz::msgs::IMU &msg)
  {
    const auto entered = Clock::now();
    std::lock_guard<std::mutex> lock(mutex_);
    if (sensorFault_) return;
    const auto now = Clock::now();
    WarnSlowSensorIo("IMU callback mutex", entered, now);
    const auto mapped = MapTimestamp(msg.header(), *imuClock_, now, "IMU");
    if (!mapped) {
      if (!telemetryOnly_) LatchSensorFault("invalid IMU clock");
      return;
    }
    if (!msg.has_linear_acceleration() || !msg.has_angular_velocity()) {
      RejectSensorSample("invalid IMU sample");
      return;
    }
    // In closed-loop mode require all inputs before consuming auxiliary fields.
    if (!telemetryOnly_ && (!magneticClock_->Healthy(now) || !pressureClock_->Healthy(now))) {
      if (sensorsStarted_) LatchSensorFault("magnetometer or pressure input stopped");
      return;
    }
    const auto sample = assembler_->Imu(BodyVector(msg.linear_acceleration(), imuToBody_),
      BodyVector(msg.angular_velocity(), imuToBody_), now);
    if (!sample || (!telemetryOnly_ && !assembler_->Healthy(now))) {
      RejectSensorSample("invalid IMU or stale auxiliary measurements");
      return;
    }
    PublishSensor(*sample, *mapped);
  }

  void PublishSensor(const HitlSensorAssembler::Sample &sample, int64_t stamp)
  {
    const auto packet = sensorEncoder_->Encode(sample, static_cast<uint64_t>(stamp / 1000));
    if (!packet) {
      RejectSensorSample("invalid HIL_SENSOR raw encoding");
      return;
    }
    auto output = *packet;
    output.header.stamp = rclcpp::Time(stamp, RCL_SYSTEM_TIME);
    const auto publishing = Clock::now();
    publisher_->publish(output);
    WarnSlowSensorIo("HIL_SENSOR raw MAVLink publication", publishing, Clock::now());
    sensorsStarted_ = true;
  }

  void WarnSlowSensorIo(const char *operation, Clock::time_point start, Clock::time_point end)
  {
    const double elapsedMs = std::chrono::duration<double, std::milli>(end - start).count();
    if (elapsedMs > 20.0) {
      RCLCPP_WARN(get_logger(), "%s took %.3f ms; diagnostic only, freshness limits unchanged",
        operation, elapsedMs);
    }
  }

  void OnMagneticField(const gz::msgs::Magnetometer &msg)
  {
    const auto entered = Clock::now();
    std::lock_guard<std::mutex> lock(mutex_);
    if (sensorFault_) return;
    const auto now = Clock::now();
    WarnSlowSensorIo("magnetometer callback mutex", entered, now);
    const auto mapped = MapTimestamp(msg.header(), *magneticClock_, now, "Magnetometer");
    if (!mapped) {
      if (!telemetryOnly_) LatchSensorFault("invalid magnetometer clock");
      return;
    }
    if (!msg.has_field_tesla() ||
      !assembler_->MagneticField(BodyVector(msg.field_tesla(), magToBody_), now)) {
      RejectSensorSample("invalid magnetometer sample");
      return;
    }
    if (telemetryOnly_) PublishSensor(assembler_->TakeAuxiliaryUpdates(now), *mapped);
  }

  void OnPressure(const gz::msgs::FluidPressure &msg)
  {
    const auto entered = Clock::now();
    std::lock_guard<std::mutex> lock(mutex_);
    if (sensorFault_) return;
    const auto now = Clock::now();
    WarnSlowSensorIo("pressure callback mutex", entered, now);
    const double pressure = msg.pressure();
    // Gazebo FluidPressure has no altitude or temperature. Use the standard
    // troposphere rather than coupling this measurement to GPS or world pose.
    const double altitude = 44330.0 * (1.0 - std::pow(pressure / 101325.0, 0.190263));
    const double temperature = 15.0 - 0.0065 * altitude;
    const auto mapped = MapTimestamp(msg.header(), *pressureClock_, now, "Pressure");
    if (!mapped) {
      if (!telemetryOnly_) LatchSensorFault("invalid barometer clock");
      return;
    }
    if (!assembler_->Pressure(pressure, altitude, temperature, now)) {
      RejectSensorSample("invalid barometer sample");
      return;
    }
    if (telemetryOnly_) PublishSensor(assembler_->TakeAuxiliaryUpdates(now), *mapped);
  }

  void RejectSensorSample(const char *reason)
  {
    if (telemetryOnly_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "HIL_SENSOR sample dropped: %s", reason);
      return;
    }
    LatchSensorFault(reason);
  }

  void LatchSensorFault(const char *reason)
  {
    sensorFault_ = true;
    RCLCPP_ERROR(get_logger(), "HIL_SENSOR output latched off until restart: %s", reason);
  }

  double altitudeOffset_{0};
  uint8_t fix_{0}, satellites_{0};
  uint16_t hdop_{0}, vdop_{0};
  std::unique_ptr<HitlGpsMavlink> encoder_;
  std::unique_ptr<HitlSensorMavlink> sensorEncoder_;
  std::unique_ptr<HitlClockMapper> mapper_;
  rclcpp::Publisher<mavros_msgs::msg::Mavlink>::SharedPtr publisher_;
  std::optional<HitlClockMapper> imuClock_, magneticClock_, pressureClock_;
  std::optional<HitlSensorAssembler> assembler_;
  gz::math::Quaterniond imuToBody_, magToBody_;
  rclcpp::Clock systemClock_{RCL_SYSTEM_TIME};
  rclcpp::Publisher<msg::HitlSensorHealth>::SharedPtr healthPublisher_;
  rclcpp::TimerBase::SharedPtr healthTimer_;
  uint64_t healthInstance_{0}, healthSequence_{0};
  std::mutex mutex_;
  bool telemetryOnly_{false};
  bool sensorsStarted_{false}, sensorFault_{false};
  bool gpsValid_{false};
  // Destroy transport before callback targets.
  gz::transport::Node transport_;
};
}  // namespace usv_px4_hitl
