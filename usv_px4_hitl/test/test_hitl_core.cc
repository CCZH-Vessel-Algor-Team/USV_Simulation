#include <chrono>
#include <limits>
#include <gtest/gtest.h>
#include <mavconn/interface.hpp>
#include "usv_px4_hitl/HitlClockMapper.hh"
#include "usv_px4_hitl/HitlGpsMavlink.hh"
#include "usv_px4_hitl/HitlLeaseGuard.hh"
#include "usv_px4_hitl/HitlSensorMavlink.hh"
using namespace std::chrono_literals;
using namespace usv_px4_hitl;

class OfflineMavconn : public mavconn::MAVConnInterface {
public:
  void connect(const ReceivedCb &, const ClosedCb &) override {}
  void close() override {}
  void send_message(const mavlink::mavlink_message_t *) override {}
  void send_message(const mavlink::Message &, uint8_t) override {}
  void send_bytes(const uint8_t *, size_t) override {}
  bool is_open() override {return false;}
};

TEST(HitlCore, GpsPrecisionAndCrc)
{
  OfflineMavconn init;
  HitlGpsMavlink enc(42, 190);
  const auto msg = enc.Encode({34.69212, 119.481403, 2.5, 0.2, 0, 0}, 12345678, 3, 120, 150, 12);
  ASSERT_TRUE(msg);
  mavlink::mavlink_message_t wire{};
  ASSERT_TRUE(mavros_msgs::mavlink::convert(*msg, wire));
  mavlink::common::msg::HIL_GPS gps{};
  mavlink::MsgMap map(wire); gps.deserialize(map);
  EXPECT_EQ(gps.vn, 20); EXPECT_EQ(gps.alt, 2500); EXPECT_EQ(gps.lat, 346921200);
  uint8_t bytes[MAVLINK_MAX_PACKET_LEN]{};
  const auto len = mavlink::mavlink_msg_to_send_buffer(bytes, &wire);
  auto parse = [&](bool corrupt) {
    mavlink::mavlink_message_t buffer{}, decoded{};
    mavlink::mavlink_status_t status{}, result{};
    uint8_t framing = 0;
    for (unsigned i = 0; i < len; ++i) {
      const auto code = mavlink::mavlink_frame_char_buffer(
        &buffer, &status, (corrupt && i == 12) ? (bytes[i] ^ 1u) : bytes[i], &decoded, &result);
      if (code != mavlink::MAVLINK_FRAMING_INCOMPLETE) framing = code;
    }
    return framing;
  };
  EXPECT_EQ(parse(false), mavlink::MAVLINK_FRAMING_OK);
  EXPECT_EQ(parse(true), mavlink::MAVLINK_FRAMING_BAD_CRC);
}

TEST(HitlCore, GuardLatchesAndRequiresNewSession)
{
  HitlLeaseGuard g(200ms, 2350);
  const HitlLeaseGuard::Clock::time_point now{};
  EXPECT_FALSE(g.Accept(1, 1, 1, 1, true, true, true, true, now));
  ASSERT_TRUE(g.Authorize(1, now));
  ASSERT_TRUE(g.Accept(1, 1, 1, -0.5, true, true, true, true, now));
  EXPECT_DOUBLE_EQ(g.Get(now + 199ms, true, true, true, true).right, -1000);
  EXPECT_DOUBLE_EQ(g.Get(now + 200ms, true, true, true, true).left, 0);
  EXPECT_FALSE(g.Authorize(1, now + 200ms));
  EXPECT_TRUE(g.Authorize(2, now + 200ms));
  EXPECT_FALSE(g.Accept(2, 1, 1, 1, true, false, true, true, now + 201ms));
  EXPECT_FALSE(g.Authorized());
}

TEST(HitlCore, SensorFieldsAndTimestampFaults)
{
  const HitlSensorAssembler::Clock::time_point now{};
  HitlSensorAssembler s(200ms);
  ASSERT_TRUE(s.MagneticField({0.00002, 0, -0.00004}, now));
  ASSERT_TRUE(s.Pressure(101325, 0, 15, now));
  const auto sample = s.Imu({0, 0, 9.8}, {0, 0, 0}, now);
  ASSERT_TRUE(sample); EXPECT_EQ(sample->fieldsUpdated, 0x1bffu);
  HitlSensorMavlink sensorEnc(42, 190);
  const auto msg = sensorEnc.Encode(*sample, 12345678);
  ASSERT_TRUE(msg);
  mavlink::mavlink_message_t wire{};
  ASSERT_TRUE(mavros_msgs::mavlink::convert(*msg, wire));
  mavlink::common::msg::HIL_SENSOR raw{};
  mavlink::MsgMap map(wire); raw.deserialize(map);
  EXPECT_EQ(raw.time_usec, 12345678u);
  EXPECT_EQ(msg->sysid, 42); EXPECT_EQ(msg->compid, 190);
  EXPECT_FLOAT_EQ(raw.zacc, -9.8f);
  EXPECT_FLOAT_EQ(raw.xmag, 0.2f);
  EXPECT_FLOAT_EQ(raw.zmag, 0.4f);
  EXPECT_FLOAT_EQ(raw.abs_pressure, 1013.25f);
  EXPECT_FLOAT_EQ(raw.pressure_alt, 0.0f);
  EXPECT_FLOAT_EQ(raw.temperature, 15.0f);
  EXPECT_EQ(raw.fields_updated, 0x1bffu);
  uint8_t bytes[MAVLINK_MAX_PACKET_LEN]{};
  const auto len = mavlink::mavlink_msg_to_send_buffer(bytes, &wire);
  mavlink::mavlink_message_t buffer{}, decoded{};
  mavlink::mavlink_status_t status{}, result{};
  unsigned framing = mavlink::MAVLINK_FRAMING_INCOMPLETE;
  for (unsigned i = 0; i < len; ++i)
    framing = mavlink::mavlink_frame_char_buffer(
      &buffer, &status, bytes[i], &decoded, &result);
  EXPECT_EQ(framing, mavlink::MAVLINK_FRAMING_OK);
  ASSERT_TRUE(s.Imu({0, 0, 9.8}, {0, 0, 0}, now + 10ms));
  EXPECT_FALSE(s.Healthy(now + 200ms));
  HitlClockMapper clock(200ms, 50ms);
  ASSERT_TRUE(clock.Map(1000000000, 1700000000000000000LL, now));
  EXPECT_EQ(clock.Map(1100000000, 1700000000110000000LL, now + 110ms),
    1700000000100000000LL);
  EXPECT_FALSE(clock.Map(1100000000, 1700000000120000000LL, now + 120ms));
  EXPECT_FALSE(clock.Healthy(now + 120ms));
}

TEST(HitlCore, ClockFailureDiagnosticsPreserveFirstFaultAndDeadlines)
{
  const HitlClockMapper::Clock::time_point now{};
  constexpr int64_t epoch = 1700000000000000000LL;
  HitlClockMapper clock(500ms, 50ms);
  ASSERT_TRUE(clock.Map(1000000000, epoch, now));
  EXPECT_FALSE(clock.Map(1100000000, epoch + 210000000, now + 210ms));
  EXPECT_STREQ(clock.FailureReason(), "simulation/receipt clock drift");
  EXPECT_EQ(clock.SimulationDriftNs(), -110000000);
  EXPECT_EQ(clock.SystemDriftNs(), 0);
  EXPECT_EQ(clock.SampleDeltaNs(), 100000000);
  EXPECT_EQ(clock.ArrivalGapNs(), 210000000);
  EXPECT_FALSE(clock.Map(1100000000, epoch, now));
  EXPECT_STREQ(clock.FailureReason(), "simulation/receipt clock drift");
  clock.Reset();
  EXPECT_FALSE(clock.Faulted());
  EXPECT_STREQ(clock.FailureReason(), "none");
  ASSERT_TRUE(clock.Map(1000000000, epoch, now));
  EXPECT_FALSE(clock.Map(1000000000, epoch + 10000000, now + 10ms));
  EXPECT_STREQ(clock.FailureReason(), "non-increasing sample time");
  clock.Reset();
  ASSERT_TRUE(clock.Map(1000000000, epoch, now));
  EXPECT_FALSE(clock.Map(1500000000, epoch + 500000000, now + 500ms));
  EXPECT_STREQ(clock.FailureReason(), "input gap");
}

TEST(HitlCore, ClockTimingTraceIsBoundedOrderedAndFrozenOnFirstFault)
{
  const HitlClockMapper::Clock::time_point now{};
  constexpr int64_t epoch = 1700000000000000000LL;
  HitlClockMapper clock(500ms, 100ms);
  for (int64_t i = 0; i < 40; ++i)
    ASSERT_TRUE(clock.Map(i * 10000000, epoch + i * 10000000, now + i * 10ms));
  auto trace = clock.TimingTrace();
  ASSERT_EQ(trace.size(), 32u);
  EXPECT_EQ(trace.front().simulationNs, 80000000);
  EXPECT_EQ(trace.back().simulationNs, 390000000);
  EXPECT_EQ(trace.back().receiptNs, 390000000);
  EXPECT_EQ(trace.back().epochNs, epoch + 390000000);
  // A delayed callback crosses the original 100ms drift budget; no new grace.
  EXPECT_FALSE(clock.Map(400000000, epoch + 510000000, now + 510ms));
  EXPECT_STREQ(clock.FailureReason(), "simulation/receipt clock drift");
  trace = clock.TimingTrace();
  ASSERT_EQ(trace.size(), 32u);
  EXPECT_EQ(trace.front().simulationNs, 90000000);
  EXPECT_EQ(trace.back().simulationNs, 400000000);
  EXPECT_EQ(trace.back().receiptNs, 510000000);
  EXPECT_FALSE(clock.Map(500000000, epoch + 520000000, now + 520ms));
  EXPECT_EQ(clock.TimingTrace().back().simulationNs, 400000000);
  clock.Reset();
  EXPECT_TRUE(clock.TimingTrace().empty());
  ASSERT_TRUE(clock.Map(0, epoch, now));
  EXPECT_EQ(clock.TimingTrace().size(), 1u);
}

TEST(HitlCore, TelemetryAcceptsReturningSamplesAndDropsOnlyInvalidTimestamps)
{
  const HitlClockMapper::Clock::time_point now{};
  constexpr int64_t epoch = 1700000000000000000LL;
  HitlClockMapper clock(500ms, 100ms, HitlClockMapper::Policy::Telemetry);
  ASSERT_TRUE(clock.Map(0, epoch, now));
  EXPECT_EQ(clock.Map(160000000, epoch + 262000000, now + 262ms), epoch + 160000000);
  EXPECT_TRUE(clock.SimulationDriftExceeded());
  EXPECT_EQ(clock.SimulationDriftNs(), -102000000);
  EXPECT_TRUE(clock.Healthy(now + 761ms));
  EXPECT_FALSE(clock.Healthy(now + 762ms));
  EXPECT_EQ(clock.Map(460000000, epoch + 762000000, now + 762ms), epoch + 460000000);
  EXPECT_TRUE(clock.InputGapExceeded());
  EXPECT_FALSE(clock.Map(460000000, epoch + 772000000, now + 772ms));
  EXPECT_STREQ(clock.FailureReason(), "non-increasing sample time");
  EXPECT_FALSE(clock.Map(450000000, epoch + 782000000, now + 782ms));
  EXPECT_FALSE(clock.Map(-1, epoch + 792000000, now + 792ms));
  EXPECT_FALSE(clock.Faulted());
  // Once established, the wire timeline is based on sample time even if
  // the host wall clock is adjusted backwards.
  EXPECT_EQ(clock.Map(470000000, epoch - 1000000000, now + 802ms), epoch + 470000000);
  EXPECT_FALSE(clock.InputGapExceeded());
}
