/* Copyright 2026. Licensed under the Apache License, Version 2.0. */

#ifndef VRX_GZ__M5CFDMODEL_HH_
#define VRX_GZ__M5CFDMODEL_HH_

#include <array>
#include <cmath>
#include <stdexcept>

#include <Eigen/Cholesky>
#include <Eigen/Core>

namespace vrx
{
/// M5 CFD engineering model, 0-to-3 v0.1/v0.2, SI / body FLU.
/// Data support is forward u=0.5..3 m/s for resistance, u=1..3 and
/// |beta|<=6 degrees for static yaw, and two finite-frequency yaw anchors.
/// These are provenance bounds, NOT runtime limits: all finite velocities
/// are evaluated using the explicit extrapolations below.
class M5CfdModel
{
  public: struct Parameters
  {
    double mass;
    double cgX;
    double cgY;
    double yawInertia;
    // Owork position in base_link, with parallel FLU axes (metres).
    double originX;
    double originY;
    double zeroYawLinear;
    double zeroYawQuadratic;
  };

  public: struct Result
  {
    Eigen::Vector3d acceleration;
    Eigen::Vector3d velocityAtOrigin;
    Eigen::Vector3d hydrodynamicsAtOrigin;
    Eigen::Matrix3d rigidCoriolis;
  };

  public: explicit M5CfdModel(const Parameters &_parameters, bool _v02 = false)
    : parameters(_parameters), v02(_v02)
  {
    const auto &p = this->parameters;
    for (double value : {p.mass, p.cgX, p.cgY, p.yawInertia,
      p.originX, p.originY, p.zeroYawLinear, p.zeroYawQuadratic})
    {
      if (!std::isfinite(value))
        throw std::invalid_argument("M5 CFD: non-finite configuration");
    }
    if (p.mass <= 0 || p.yawInertia <= 0 || p.zeroYawLinear < 0 ||
      p.zeroYawQuadratic < 0)
      throw std::invalid_argument("M5 CFD: invalid mass, inertia or yaw prior");

    // nu_O = T nu_base; both velocities are expressed in the same FLU axes.
    this->toOrigin << 1, 0, -p.originY,
      0, 1, p.originX,
      0, 0, 1;
    this->rigidMass << p.mass, 0, -p.mass * p.cgY,
      0, p.mass, p.mass * p.cgX,
      -p.mass * p.cgY, p.mass * p.cgX,
      p.yawInertia + p.mass * (p.cgX * p.cgX + p.cgY * p.cgY);
    // Symmetric part of the v4 zero-frequency BEM matrix at Owork.
    // Translational entries kg; translation/yaw kg*m; yaw diagonal kg*m^2.
    Eigen::Matrix3d addedMass;
    addedMass << 150.96834870812731, 0.19179152607235772, -0.05324807867693859,
      0.19179152607235772, 2179.0366651548147, -412.826451690375,
      -0.05324807867693859, -412.826451690375, 2899.7484261545783;
    this->massAtBase = this->toOrigin.transpose() *
      (this->rigidMass + addedMass) * this->toOrigin;
    this->factor.compute(this->massAtBase);
    if (this->factor.info() != Eigen::Success || !this->factor.isPositive())
      throw std::invalid_argument("M5 CFD: mass matrix is not positive definite");
  }

  public: Result Evaluate(const Eigen::Vector3d &_velocity,
    const Eigen::Vector3d &_externalLoad) const
  {
    if (!_velocity.allFinite() || !_externalLoad.allFinite())
      throw std::invalid_argument("M5 CFD: non-finite velocity or load");
    Result result;
    result.velocityAtOrigin = this->toOrigin * _velocity;
    result.hydrodynamicsAtOrigin = this->Hydrodynamics(result.velocityAtOrigin);
    const auto &p = this->parameters;
    const auto &v = result.velocityAtOrigin;
    const double px = p.mass * (v[0] - p.cgY * v[2]);
    const double py = p.mass * (v[1] + p.cgX * v[2]);
    Eigen::Matrix3d coriolis;
    coriolis << 0, 0, -py, 0, 0, px, py, -px, 0;
    result.rigidCoriolis = this->toOrigin.transpose() * coriolis * this->toOrigin;
    // tau_H already contains the combined fluid velocity-dependent terms.
    // No additional C_A or finite-frequency acceleration fit is added here.
    result.acceleration = this->factor.solve(_externalLoad +
      this->toOrigin.transpose() * result.hydrodynamicsAtOrigin -
      result.rigidCoriolis * _velocity);
    return result;
  }

  public: Eigen::Vector3d Hydrodynamics(const Eigen::Vector3d &_velocity) const
  {
    const double u = _velocity[0];
    const double v = _velocity[1];
    const double r = _velocity[2];
    const double speed = std::abs(u);
    // Reverse flow is an engineering extension, not reverse CFD calibration:
    // resistance/damping use |u|; Yr and the static yaw moment reverse with u.
    // atan2(v, |u|) avoids a spurious +/-pi yaw moment in straight reverse.
    const double direction = u < 0 ? -1.0 : (u > 0 ? 1.0 : 0.0);
    const double beta = (u == 0 && v == 0) ? 0.0 : std::atan2(v, speed);
    const double alpha = speed <= 1 ? 0.0 : (speed >= 3 ? 1.0 : (speed - 1) / 2);
    // v0.2 restores source precision; v0.1 retains its published coefficients.
    const double yr = direction * ((1 - alpha) * speed *
      (this->v02 ? 869.354887734138 : 869.355) + alpha * (speed / 3) *
      (this->v02 ? 2131.728916765333 : 2131.728917));
    const double dr = (1 - alpha) * speed *
      (this->v02 ? 2338.720055417689 : 2338.720055) + alpha * (speed / 3) *
      (this->v02 ? 8998.256448717362 : 8998.256449);
    const double low = speed < 1 ? std::pow(1 - speed * speed, 2) : 0.0;
    const double yawPrior = -low * (this->parameters.zeroYawLinear * r +
      this->parameters.zeroYawQuadratic * std::abs(r) * r);
    return Eigen::Vector3d(
      -ResistanceCoefficient(speed) * std::abs(u) * u,
      -743.77241882 * std::hypot(u, v) * v + yr * r,
      direction * speed * speed * StaticYawCoefficient(speed, beta) - dr * r + yawPrior);
  }

  public: const Eigen::Matrix3d &MassAtBase() const
  {
    return this->massAtBase;
  }

  private: template<std::size_t N>
  static double Linear(const std::array<double, N> &_x,
    const std::array<double, N> &_y, double _value)
  {
    std::size_t upper = 1;
    while (upper + 1 < N && _value > _x[upper])
      ++upper;
    // End-segment extrapolation, never input clipping.
    return _y[upper - 1] + (_y[upper] - _y[upper - 1]) *
      (_value - _x[upper - 1]) / (_x[upper] - _x[upper - 1]);
  }

  private: static double ResistanceCoefficient(double _speed)
  {
    static constexpr std::array<double, 8> speeds{{.5, 1, 1.5, 1.75, 2, 2.25, 2.5, 3}};
    static constexpr std::array<double, 8> coefficients{{
      59.58879502113374, 57.463811692749786, 61.46357331667135,
      69.44122980147887, 78.2041767667152, 97.18953264039035,
      111.96093400626471, 114.17392359407096}};
    return _speed < .5 ? coefficients[0] : Linear(speeds, coefficients, _speed);
  }

  private: static double StaticYawCoefficient(double _speed, double _beta)
  {
    // Tables contain N/u^2 at the actual available angle nodes, in radians.
    // Missing angle cases are not zero-filled. Beyond 6 degrees and 3 m/s,
    // continue the final segment. Below 1 m/s retain the 1 m/s coefficient.
    constexpr double rad = 3.14159265358979323846 / 180;
    static constexpr std::array<double, 3> lowAngles{{0, 3 * rad, 6 * rad}};
    static constexpr std::array<double, 5> highAngles{{0, 1.5 * rad, 3 * rad, 4.5 * rad, 6 * rad}};
    static constexpr std::array<double, 3> row1{{0, -52.553088677612934, -109.10630726461382}};
    static constexpr std::array<double, 3> row15{{0, -116.16968237796084 / 2.25,
      -238.54323279559384 / 2.25}};
    static constexpr std::array<double, 3> row225{{0, -214.68891952218058 / 5.0625,
      -474.9984408170276 / 5.0625}};
    static constexpr std::array<double, 5> row3{{0, -145.4582489447026 / 9,
      -291.8474269231489 / 9, -546.586083244649 / 9, -1021.2138655467809 / 9}};
    const double angle = std::abs(_beta);
    const std::array<double, 4> values{{Linear(lowAngles, row1, angle),
      Linear(lowAngles, row15, angle), Linear(lowAngles, row225, angle),
      Linear(highAngles, row3, angle)}};
    static constexpr std::array<double, 4> speeds{{1, 1.5, 2.25, 3}};
    const double value = _speed < 1 ? values[0] : Linear(speeds, values, _speed);
    return _beta < 0 ? -value : value;
  }

  private: Parameters parameters;
  private: bool v02;
  private: Eigen::Matrix3d toOrigin;
  private: Eigen::Matrix3d rigidMass;
  private: Eigen::Matrix3d massAtBase;
  private: Eigen::LDLT<Eigen::Matrix3d> factor;
};
}  // namespace vrx

#endif  // VRX_GZ__M5CFDMODEL_HH_
