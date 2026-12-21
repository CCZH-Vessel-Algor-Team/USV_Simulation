#include <chrono>
#include <limits>
#include <gtest/gtest.h>
#include "usv_px4_hitl/HitlActuatorStream.hh"

using namespace std::chrono_literals;
using namespace usv_px4_hitl;
using Time = HitlActuatorStream::Clock::time_point;
constexpr int64_t kEpoch = 1700000000000000000LL;

namespace {
HitlActuatorFrame Frame(uint64_t usec = 1000000)
{
  HitlActuatorFrame frame;
  frame.timeUsec = usec; frame.mode = 128 | 32;
  frame.controls[0] = 0.5f; frame.controls[1] = -0.25f;
  return frame;
}
}  // namespace

TEST(HitlActuatorStream, ExplicitMappingAndSignedValues)
{
  HitlActuatorStream stream(200ms, 100ms, 1, 0, -1, 1);
  const auto sample = stream.Observe(Frame(), kEpoch, kEpoch, Time{});
  ASSERT_TRUE(sample);
  EXPECT_DOUBLE_EQ(sample->left, 0.25);
  EXPECT_DOUBLE_EQ(sample->right, 0.5);
  EXPECT_EQ(sample->stampNs, kEpoch);
  EXPECT_TRUE(stream.Healthy(kEpoch, Time{}));
}

TEST(HitlActuatorStream, PositiveControlsDoNotImplyArmedOrHil)
{
  for (const uint8_t mode : {uint8_t{0}, uint8_t{32}, uint8_t{128}}) {
    HitlActuatorStream stream(200ms, 100ms, 0, 1, 1, 1);
    auto frame = Frame(); frame.mode = mode; frame.controls.fill(0.5f);
    EXPECT_FALSE(stream.Observe(frame, kEpoch, kEpoch, Time{}));
    EXPECT_FALSE(stream.Healthy(kEpoch, Time{}));
    EXPECT_FALSE(stream.Faulted());  // Normal disarmed data may prime the clock.
    frame.mode = 128 | 32; frame.timeUsec += 10000;
    EXPECT_TRUE(stream.Observe(frame, kEpoch + 10000000, kEpoch + 10000000, Time{} + 10ms));
  }
}

TEST(HitlActuatorStream, DuplicateAndRewoundSampleTimeLatchUntilRestart)
{
  for (const uint64_t usec : {1000000u, 999999u}) {
    HitlActuatorStream stream(200ms, 100ms, 0, 1, 1, 1);
    ASSERT_TRUE(stream.Observe(Frame(), kEpoch, kEpoch, Time{}));
    EXPECT_FALSE(stream.Observe(Frame(usec), kEpoch + 10000000,
      kEpoch + 10000000, Time{} + 10ms));
    EXPECT_TRUE(stream.Faulted());
    EXPECT_FALSE(stream.Observe(Frame(1020000), kEpoch + 20000000,
      kEpoch + 20000000, Time{} + 20ms));
  }
}

TEST(HitlActuatorStream, GapCannotBeRefreshedByReturningData)
{
  HitlActuatorStream stream(200ms, 100ms, 0, 1, 1, 1);
  ASSERT_TRUE(stream.Observe(Frame(), kEpoch, kEpoch, Time{}));
  stream.Check(kEpoch + 200000000, Time{} + 200ms);
  EXPECT_TRUE(stream.Faulted());
  EXPECT_FALSE(stream.Observe(Frame(1201000), kEpoch + 201000000,
    kEpoch + 201000000, Time{} + 201ms));
}

TEST(HitlActuatorStream, ReceiveQueueAgeIsNotRestampedAsCallbackTime)
{
  HitlActuatorStream stream(200ms, 100ms, 0, 1, 1, 1);
  ASSERT_TRUE(stream.Observe(Frame(), kEpoch, kEpoch, Time{}));
  const auto sample = stream.Observe(Frame(1020000), kEpoch + 20000000,
    kEpoch + 50000000, Time{} + 50ms);
  ASSERT_TRUE(sample);
  EXPECT_EQ(sample->stampNs, kEpoch + 20000000);
  EXPECT_LT(sample->stampNs, kEpoch + 50000000);
}

TEST(HitlActuatorStream, BadValuesFlagsAndTimeAreNotClampedIntoCommands)
{
  for (int fault = 0; fault < 6; ++fault) {
    HitlActuatorStream stream(200ms, 100ms, 0, 1, 1, 1);
    auto frame = Frame();
    if (fault == 0) frame.controls[0] = 1.01f;
    if (fault == 1) frame.controls[15] = std::numeric_limits<float>::quiet_NaN();
    if (fault == 2) frame.controls[1] = std::numeric_limits<float>::infinity();
    if (fault == 3) frame.flags = 1;  // Not a channel-enable mask.
    if (fault == 4) frame.timeUsec = 0;
    if (fault == 5) frame.timeUsec = std::numeric_limits<uint64_t>::max();
    EXPECT_FALSE(stream.Observe(frame, kEpoch, kEpoch, Time{}));
    EXPECT_TRUE(stream.Faulted());
  }
}

TEST(HitlActuatorStream, SourceStampReplayFutureAndClockDriftFailClosed)
{
  for (int fault = 0; fault < 3; ++fault) {
    HitlActuatorStream stream(200ms, 100ms, 0, 1, 1, 1);
    ASSERT_TRUE(stream.Observe(Frame(), kEpoch, kEpoch, Time{}));
    const auto receipt = kEpoch + (fault == 0 ? 0 : fault == 1 ? 30000000 : 20000000);
    EXPECT_FALSE(stream.Observe(Frame(fault == 2 ? 1300000 : 1020000), receipt,
      kEpoch + 20000000, Time{} + 20ms));
    EXPECT_TRUE(stream.Faulted());
  }
}

TEST(HitlActuatorStream, InvalidChannelOrSignConfigurationIsRejected)
{
  EXPECT_THROW((HitlActuatorStream(200ms, 100ms, -1, 1, 1, 1)), std::invalid_argument);
  EXPECT_THROW((HitlActuatorStream(200ms, 100ms, 0, 16, 1, 1)), std::invalid_argument);
  EXPECT_THROW((HitlActuatorStream(200ms, 100ms, 1, 1, 1, 1)), std::invalid_argument);
  EXPECT_THROW((HitlActuatorStream(200ms, 100ms, 0, 1, 0, 1)), std::invalid_argument);
}

TEST(HitlActuatorSession, StartupCannotAdoptActiveSession)
{
  HitlActuatorSession session;
  session.Observe(true, 42, true);
  EXPECT_FALSE(session.Bind());
  EXPECT_EQ(session.Bound(), 0u);
  session.Observe(false, 42, true);
  EXPECT_TRUE(session.BaselineReady());
  session.Observe(true, 42, true);
  EXPECT_FALSE(session.Bind());
  session.Observe(false, 42, true);
  session.Observe(true, 43, true);
  ASSERT_TRUE(session.Bind());
  EXPECT_EQ(session.NextSequence(), 1u);
  EXPECT_EQ(session.NextSequence(), 2u);
}

TEST(HitlActuatorSession, FaultRecoveryRequiresDifferentExplicitSession)
{
  HitlActuatorSession session;
  session.Observe(false, 0, true);
  session.Observe(true, 1, true);
  ASSERT_TRUE(session.Bind());
  EXPECT_EQ(session.Drop(), 1u);
  session.Observe(true, 1, true);
  EXPECT_FALSE(session.Bind());
  session.Observe(false, 1, true);
  session.Observe(true, 2, true);
  ASSERT_TRUE(session.Bind());
  session.Observe(true, 2, false);
  EXPECT_EQ(session.Bound(), 0u);
  session.Observe(true, 2, true);
  EXPECT_FALSE(session.Bind());
}
