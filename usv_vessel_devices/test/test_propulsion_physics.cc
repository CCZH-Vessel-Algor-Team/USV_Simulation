#include <cmath>
#include <limits>
#include <gtest/gtest.h>
#include "usv_vessel_devices/PropulsionPhysics.hh"

using usv_vessel_devices::SubmergedDiskFraction;
using usv_vessel_devices::PropellerSpeed;

TEST(PropulsionPhysics, LinkedSteeringAndDifferentialThrustCombineInFLU)
{
  using usv_vessel_devices::M5VectorLoad;
  const auto differential = M5VectorLoad(100., 300., 0., -3.);
  EXPECT_DOUBLE_EQ(differential.surge, 400.);
  EXPECT_DOUBLE_EQ(differential.sway, 0.);
  EXPECT_DOUBLE_EQ(differential.yaw, 143.);
  const auto vector = M5VectorLoad(200., 200., std::asin(0.4), -3.);
  EXPECT_NEAR(vector.sway, 160., 1e-10);
  EXPECT_NEAR(vector.yaw, -480., 1e-10);
  const auto mixed = M5VectorLoad(100., 300., -std::asin(0.4), -3.);
  EXPECT_NEAR(mixed.yaw, 480. + 143. * std::sqrt(0.84), 1e-10);
}

TEST(PropulsionPhysics, DiskImmersionIsContinuousAndSymmetric)
{
  EXPECT_DOUBLE_EQ(SubmergedDiskFraction(-0.1, 0.1), 0.0);
  EXPECT_DOUBLE_EQ(SubmergedDiskFraction(0.1, 0.1), 1.0);
  EXPECT_DOUBLE_EQ(SubmergedDiskFraction(0.0, 0.1), 0.5);
  EXPECT_NEAR(SubmergedDiskFraction(0.05, 0.1) + SubmergedDiskFraction(-0.05, 0.1), 1.0, 1e-12);
  EXPECT_LT(SubmergedDiskFraction(-0.05, 0.1), SubmergedDiskFraction(0.05, 0.1));
}

TEST(PropulsionPhysics, HorizontalDiskAndInvalidInput)
{
  EXPECT_DOUBLE_EQ(SubmergedDiskFraction(-0.001, 0.0), 0.0);
  EXPECT_DOUBLE_EQ(SubmergedDiskFraction(0.001, 0.0), 1.0);
  EXPECT_DOUBLE_EQ(SubmergedDiskFraction(0.0, 0.0), 0.5);
  EXPECT_DOUBLE_EQ(SubmergedDiskFraction(NAN, 0.1), 0.0);
  EXPECT_DOUBLE_EQ(SubmergedDiskFraction(0.0, -1.0), 0.0);
}

TEST(PropulsionPhysics, RotationIsIndependentOfImmersion)
{
  const double speed = PropellerSpeed(100.0, 1000.0, 0.004422, 0.2);
  EXPECT_GT(speed, 0.0);
  EXPECT_DOUBLE_EQ(PropellerSpeed(-100.0, 1000.0, 0.004422, 0.2), -speed);
  EXPECT_DOUBLE_EQ(PropellerSpeed(0.0, 1000.0, 0.004422, 0.2), 0.0);
  EXPECT_DOUBLE_EQ(PropellerSpeed(NAN, 1000.0, 0.004422, 0.2), 0.0);
}
