// Copyright 2026 CCZH Vessel Algorithm Team
// Licensed under the Apache License, Version 2.0.
#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>
#include <gz/sim/components/Inertial.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/msgs/vector3d.pb.h>
#include <gz/transport/Node.hh>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include "M5CfdModel.hh"
#include "usv_vessel_devices/PropulsionPhysics.hh"

namespace usv_vessel_devices
{
// All calls except the transport callbacks run under the device system lock.
class M5Vector
{
  using Scalar = std_msgs::msg::Float64;
  using State = std_msgs::msg::Float64MultiArray;
  using ECM = gz::sim::EntityComponentManager;
  using Vector = gz::math::Vector3d;

public:
  M5Vector(const gz::sim::Model &model, ECM &ecm, rclcpp::Node &node,
    const std::string &ns, double x, double limit)
  : hull_(model.LinkByName(ecm, ns + "/base_link")), links_(model.Links(ecm)),
    x_(x), limit_(limit)
  {
    if (!hull_.Valid(ecm) || !std::isfinite(x_) || x_ >= 0 ||
      !std::isfinite(limit_) || limit_ <= 0 || limit_ > M_PI / 2)
      throw std::invalid_argument("Invalid M5 vector geometry");
    hull_.EnableVelocityChecks(ecm);
    const auto carrier = Carrier(ecm);
    RCLCPP_INFO_STREAM(node.get_logger(), "M5 vector carrier: " << links_.size()
      << " links, mass=" << carrier.MassMatrix().Mass() << " kg, CG="
      << carrier.Pose().Pos() << " m, Izz=" << carrier.Moi()(2, 2) << " kg m^2");
    for (size_t i = 0; i < 2; ++i)
    {
      const auto name = ns + (i ? "/right" : "/left") + "_chassis_engine_joint";
      steering_[i] = gz::sim::Joint(model.JointByName(ecm, name));
      if (!steering_[i].Valid(ecm)) throw std::runtime_error("Missing " + name);
      steering_[i].EnablePositionCheck(ecm);
      steering_[i].EnableVelocityCheck(ecm);
    }
    const std::array<std::string, 3> topics{"left/power", "right/power", "steering_angle"};
    for (size_t i = 0; i < topics.size(); ++i)
    {
      inputs_[i] = node.create_subscription<Scalar>("/" + ns + "/thrusters/" + topics[i],
        rclcpp::QoS(1), [this, i](Scalar::ConstSharedPtr msg)
        {
          std::lock_guard<std::mutex> lock(mutex_);
          values_[i] = msg->data;
          fresh_[i] = true;
        });
    }
    state_ = node.create_publisher<State>("/" + ns + "/fossen/state", 1);
    transport_.Subscribe("/vrx/wind/velocity_cmd", &M5Vector::Wind, this);
  }

  void Reset()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    fresh_ = {};
    received_ = {{-1., -1., -1.}};
    target_ = 0.;
    wind_ = Vector::Zero;
    nextReport_ = 0.;
  }

  std::array<double, 2> Commands(const gz::sim::UpdateInfo &info, ECM &ecm)
  {
    const double now = std::chrono::duration<double>(info.simTime).count();
    const double dt = std::chrono::duration<double>(info.dt).count();
    std::lock_guard<std::mutex> lock(mutex_);
    bool live = true;
    for (size_t i = 0; i < values_.size(); ++i)
    {
      if (fresh_[i]) received_[i] = now;
      fresh_[i] = false;
      live = live && std::isfinite(values_[i]) && now >= received_[i] && now - received_[i] <= 0.5;
    }
    const double request = live ? std::clamp(values_[2], -limit_, limit_) : 0.;
    target_ += std::clamp(request - target_, -0.8 * dt, 0.8 * dt);
    angle_ = 0.;
    for (auto &joint : steering_)
    {
      const auto q = joint.Position(ecm);
      const auto w = joint.Velocity(ecm);
      if (!q || q->empty() || !w || w->empty() || !std::isfinite(q->front()) ||
        !std::isfinite(w->front()))
      {
        live = false;
        continue;
      }
      angle_ += 0.5 * q->front();
      // Same reference and servo gains as the two M10 outboards.
      const double effort = 1500. * (target_ - q->front()) - 65. * w->front();
      joint.SetForce(ecm, {std::clamp(effort, -1000., 1000.)});
    }
    angle_ = std::clamp(angle_, -limit_, limit_);
    for (size_t i = 0; i < 2; ++i)
      power_[i] = live ? std::clamp(values_[i], 0., 20.) : 0.;
    return {Thrust(power_[0]), Thrust(power_[1])};
  }

  void Apply(const gz::sim::UpdateInfo &info, ECM &ecm, double left, double right)
  {
    const auto pose = hull_.WorldPose(ecm);
    const auto linear = hull_.WorldLinearVelocity(ecm);
    const auto angular = hull_.WorldAngularVelocity(ecm);
    if (!pose || !linear || !angular) return;
    const auto &rot = pose->Rot();
    const auto v = rot.RotateVectorReverse(*linear);
    const double r = rot.RotateVectorReverse(*angular).Z();
    const auto [X, Y, N] = M5VectorLoad(left, right, angle_, x_);
    Vector relative;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      relative = wind_ - *linear;
    }
    const auto wind = rot.RotateVectorReverse(Vector(0.5 * relative.X() * std::abs(relative.X()),
      0.5 * relative.Y() * std::abs(relative.Y()), 0.));
    const Eigen::Vector3d load(X + wind.X(), Y + wind.Y(), N - 0.66 * relative.X() * relative.Y());
    const auto a = cfd_.Evaluate({v.X(), v.Y(), r}, load).acceleration;

    // Convert the M5 base_link acceleration to a wrench at the M10 link origin.
    // a_G = a_base + alpha x OG + omega x (omega x OG).
    const auto carrier = Carrier(ecm);
    const auto &cg = carrier.Pose().Pos();
    const double mass = carrier.MassMatrix().Mass();
    const Vector force(mass * (a[0] - r * v.Y() - cg.Y() * a[2] - cg.X() * r * r),
      mass * (a[1] + r * v.X() + cg.X() * a[2] - cg.Y() * r * r), 0.);
    const auto torque = cg.Cross(force) + Vector(0., 0., carrier.Moi()(2, 2) * a[2]);
    hull_.AddWorldWrench(ecm, rot.RotateVector(force), rot.RotateVector(torque));
    const double now = std::chrono::duration<double>(info.simTime).count();
    if (now >= nextReport_)
    {
      State msg;
      msg.data = {now, pose->Pos().X(), pose->Pos().Y(), rot.Yaw(), v.X(), v.Y(), r,
        a[0], a[1], a[2], left, right, angle_, power_[0], power_[1], X, Y, N, target_};
      state_->publish(msg);
      nextReport_ = now + 0.02;
    }
  }

private:
  // Gazebo has already lumped fixed links. Sum each remaining physical link
  // once in base_link axes, including the current poses of articulated devices.
  // This is the locked inertia at this instant; joint reactions stay in Gazebo.
  gz::math::Inertiald Carrier(const ECM &ecm) const
  {
    const auto *base = ecm.Component<gz::sim::components::Pose>(hull_.Entity());
    if (!base) throw std::runtime_error("Missing M10 base_link pose");
    const auto toBase = base->Data().Inverse();
    gz::math::Inertiald total;
    for (const auto link : links_)
    {
      const auto *pose = ecm.Component<gz::sim::components::Pose>(link);
      const auto *inertia = ecm.Component<gz::sim::components::Inertial>(link);
      if (!pose || !inertia) throw std::runtime_error("Missing M10 link pose or inertia");
      auto part = inertia->Data();
      part.SetPose(toBase * pose->Data() * part.Pose());
      total += part;  // Rotates the tensor and applies the parallel axis theorem.
    }
    const double mass = total.MassMatrix().Mass();
    const double izz = total.Moi()(2, 2);
    if (!std::isfinite(mass) || mass <= 0. || !total.Pose().Pos().IsFinite() ||
      !std::isfinite(izz) || izz <= 0.)
      throw std::runtime_error("Invalid M10 carrier inertia");
    return total;
  }

  void Wind(const gz::msgs::Vector3d &msg)
  {
    if (!std::isfinite(msg.x()) || !std::isfinite(msg.y()) || msg.z() != 0.) return;
    std::lock_guard<std::mutex> lock(mutex_);
    wind_.Set(msg.x(), msg.y(), 0.);
  }

  static double Thrust(double kW)
  {
    // M5 X20 manufacturer static curve, forward, kW -> N.
    static constexpr std::array<std::array<double, 2>, 43> curve{{
      {0.0, 0.0}, {0.1, 87.38}, {0.2, 127.95}, {0.5, 230.96},
      {1.0, 371.87}, {1.5, 489.56}, {2.0, 594.52}, {2.5, 689.94},
      {3.0, 780.17}, {3.5, 866.44}, {4.0, 945.62}, {4.5, 1022.46},
      {5.0, 1099.37}, {5.5, 1171.86}, {6.0, 1239.52}, {6.5, 1310.98},
      {7.0, 1377.62}, {7.5, 1441.88}, {8.0, 1505.04}, {8.5, 1565.82},
      {9.0, 1626.75}, {9.5, 1687.39}, {10.0, 1748.17}, {10.5, 1805.63},
      {11.0, 1862.35}, {11.5, 1918.82}, {12.0, 1973.75}, {12.5, 2028.68},
      {13.0, 2083.40}, {13.5, 2135.84}, {14.0, 2187.63}, {14.5, 2241.17},
      {15.0, 2291.64}, {15.5, 2340.72}, {16.0, 2389.80}, {16.5, 2438.88},
      {17.0, 2487.96}, {17.5, 2537.04}, {18.0, 2586.12}, {18.5, 2634.22},
      {19.0, 2684.28}, {19.5, 2730.11}, {20.0, 2773.67},
    }};
    for (size_t i = 1; i < curve.size(); ++i)
    {
      const auto &a = curve[i - 1];
      const auto &b = curve[i];
      if (kW <= b[0]) return a[1] + (b[1] - a[1]) * (kW - a[0]) / (b[0] - a[0]);
    }
    return curve.back()[1];
  }

  vrx::M5CfdModel cfd_{{1807.7532719266608, -0.4147176863804916, 0.0006008366356692622,
    3911.2486419738657, 0.0005, -0.00038475, 252.31995126276888, 0.}, true};
  gz::sim::Link hull_;
  std::vector<gz::sim::Entity> links_;
  std::array<gz::sim::Joint, 2> steering_;
  double x_, limit_, target_{0.}, angle_{0.}, nextReport_{0.};
  std::array<double, 2> power_{};
  std::mutex mutex_;
  std::array<bool, 3> fresh_{};
  std::array<double, 3> values_{}, received_{{-1., -1., -1.}};
  Vector wind_{};
  std::array<rclcpp::Subscription<Scalar>::SharedPtr, 3> inputs_;
  rclcpp::Publisher<State>::SharedPtr state_;
  gz::transport::Node transport_;
};
}  // namespace usv_vessel_devices
