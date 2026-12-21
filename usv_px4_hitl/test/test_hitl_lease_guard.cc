#include <chrono>
#include <limits>
#include <gtest/gtest.h>
#include "usv_px4_hitl/HitlLeaseGuard.hh"
#include "usv_px4_hitl/HitlFreshness.hh"

using namespace std::chrono_literals;
using usv_px4_hitl::HitlLeaseGuard;
using Time = HitlLeaseGuard::Clock::time_point;

TEST(HitlLeaseGuard, AuthorizationExpiresEvenWithoutFirstCommand)
{
  HitlLeaseGuard guard(200ms, 2350);
  ASSERT_TRUE(guard.Authorize(1, Time{}));
  EXPECT_DOUBLE_EQ(guard.Get(Time{} + 200ms, true, true, true, true).left, 0);
  EXPECT_FALSE(guard.Authorized());
  EXPECT_FALSE(guard.Accept(1, 1, 1, 1, true, true, true, true, Time{} + 201ms));
  EXPECT_FALSE(guard.Authorize(1, Time{} + 202ms));
}

TEST(HitlLeaseGuard, DuplicateOrWrongSessionRequiresFreshAuthorization)
{
  HitlLeaseGuard guard(200ms, 2350);
  ASSERT_TRUE(guard.Authorize(1, Time{}));
  ASSERT_TRUE(guard.Accept(1, 1, 1, -1, true, true, true, true, Time{}));
  EXPECT_FALSE(guard.Accept(1, 1, 1, 1, true, true, true, true, Time{} + 1ms));
  EXPECT_DOUBLE_EQ(guard.Get(Time{} + 2ms, true, true, true, true).left, 0);
  EXPECT_FALSE(guard.Authorize(1, Time{} + 3ms));
  ASSERT_TRUE(guard.Authorize(2, Time{} + 3ms));
  EXPECT_FALSE(guard.Accept(1, 2, 1, 1, true, true, true, true, Time{} + 4ms));
  EXPECT_FALSE(guard.Authorized());
}

TEST(HitlLeaseGuard, LossOfAnyHealthFlagLatchesOff)
{
  for (int fault = 0; fault < 4; ++fault) {
    HitlLeaseGuard guard(200ms, 2350);
    ASSERT_TRUE(guard.Authorize(1, Time{}));
    ASSERT_TRUE(guard.Accept(1, 1, 1, 1, true, true, true, true, Time{}));
    const auto output = guard.Get(Time{} + 1ms, fault != 0, fault != 1, fault != 2, fault != 3);
    EXPECT_DOUBLE_EQ(output.left, 0);
    EXPECT_DOUBLE_EQ(output.right, 0);
    EXPECT_FALSE(guard.Authorized());
    EXPECT_FALSE(guard.Accept(1, 2, 1, 1, true, true, true, true, Time{} + 2ms));
  }
}

TEST(HitlLeaseGuard, InvalidDataAndClockRegressionLatchOff)
{
  HitlLeaseGuard guard(200ms, 2350);
  ASSERT_TRUE(guard.Authorize(1, Time{}));
  ASSERT_TRUE(guard.Accept(1, 1, 1, 1, true, true, true, true, Time{} + 1ms));
  guard.Get(Time{} + 10ms, true, true, true, true);
  EXPECT_FALSE(guard.Accept(1, 2, 1, 1, true, true, true, true, Time{} + 9ms));
  ASSERT_TRUE(guard.Authorize(2, Time{} + 11ms));
  EXPECT_FALSE(guard.Accept(2, 1, std::numeric_limits<double>::quiet_NaN(), 1,
    true, true, true, true, Time{} + 12ms));
  EXPECT_FALSE(guard.Authorized());
}

TEST(HitlLeaseGuard, ForceMappingAndAsymmetricNativeLimits)
{
  HitlLeaseGuard guard(200ms, 2350);
  ASSERT_TRUE(guard.Authorize(1, Time{}));
  ASSERT_TRUE(guard.Accept(1, 1, 0.5, -0.5, true, true, true, true, Time{}));
  const auto first = guard.Get(Time{}, true, true, true, true);
  EXPECT_DOUBLE_EQ(first.left, 1175);
  EXPECT_DOUBLE_EQ(first.right, -1000);
  ASSERT_TRUE(guard.Accept(1, 2, -2, 2, true, true, true, true, Time{} + 1ms));
  const auto second = guard.Get(Time{} + 1ms, true, true, true, true);
  EXPECT_DOUBLE_EQ(second.left, -1000);
  EXPECT_DOUBLE_EQ(second.right, 2350);
}

TEST(HitlLeaseGuard, InvalidConfigurationCannotAuthorize)
{
  HitlLeaseGuard badTimeout(0ms, 2350);
  HitlLeaseGuard badScale(200ms, std::numeric_limits<double>::infinity());
  EXPECT_FALSE(badTimeout.Authorize(1, Time{}));
  EXPECT_FALSE(badScale.Authorize(1, Time{}));
}

TEST(HitlFreshness, BoundedAgeAndIndependentMonotonicTimeout)
{
  usv_px4_hitl::HitlFreshness input(200ms);
  const int64_t epoch = 1700000000000000000LL;
  EXPECT_FALSE(input.Healthy(epoch, Time{}));
  ASSERT_TRUE(input.Observe(epoch, epoch, Time{}));
  EXPECT_TRUE(input.Healthy(epoch + 199000000, Time{} + 199ms));
  EXPECT_FALSE(input.Healthy(epoch + 200000000, Time{} + 199ms));
  EXPECT_FALSE(input.Healthy(epoch, Time{} + 200ms));
  EXPECT_FALSE(input.Healthy(epoch - 1, Time{} + 1ms));
  EXPECT_FALSE(input.Observe(epoch + 1, epoch, Time{} + 1ms));
}

TEST(HitlFreshness, DuplicateCannotBecomeFreshAfterInvalidation)
{
  usv_px4_hitl::HitlFreshness input(200ms);
  const int64_t epoch = 1700000000000000000LL;
  ASSERT_TRUE(input.Observe(epoch, epoch, Time{}));
  EXPECT_FALSE(input.Observe(epoch, epoch + 1000, Time{} + 1ms));
  EXPECT_FALSE(input.Observe(epoch, epoch + 2000, Time{} + 2ms));
  input.Invalidate();
  EXPECT_FALSE(input.Observe(epoch, epoch + 3000, Time{} + 3ms));
  EXPECT_TRUE(input.Observe(epoch + 4000, epoch + 4000, Time{} + 4ms));
  EXPECT_FALSE(input.Observe(epoch + 5000, epoch + 5000, Time{} + 3ms));
}
