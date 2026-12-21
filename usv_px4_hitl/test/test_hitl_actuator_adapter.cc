#include <cstdlib>
#include <chrono>
#include <thread>
#include <unistd.h>
#include <gtest/gtest.h>
#include "usv_px4_hitl/HitlActuatorAdapter.hh"

using usv_px4_hitl::HitlActuatorAdapter;
using usv_px4_hitl::DecodeHitlMavlink;

namespace {
rclcpp::NodeOptions Enabled()
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({
    rclcpp::Parameter("enable_output", true),
    rclcpp::Parameter("mavlink_source_topic", "/test/source"),
    rclcpp::Parameter("guard_state_topic", "/test/devices/hitl/state"),
    rclcpp::Parameter("command_topic", "/test/devices/hitl/command"),
    rclcpp::Parameter("fcu_system", 1), rclcpp::Parameter("fcu_component", 1),
    rclcpp::Parameter("left_channel", 0), rclcpp::Parameter("right_channel", 1),
    rclcpp::Parameter("left_sign", 1), rclcpp::Parameter("right_sign", 1),
  });
  return options;
}
auto Encoded()
{
  mavlink::common::msg::HIL_ACTUATOR_CONTROLS packet{};
  packet.time_usec = 1234567; packet.mode = 128 | 32;
  packet.controls[0] = -0.25f; packet.controls[1] = 0.5f;
  mavlink::mavlink_message_t wire{};
  mavlink::MsgMap map(wire);
  packet.serialize(map);
  const auto info = packet.get_message_info();
  mavlink::mavlink_status_t status{};
  mavlink::mavlink_finalize_message_buffer(
    &wire, 1, 1, &status, info.min_length, info.length, info.crc_extra);
  mavros_msgs::msg::Mavlink result;
  EXPECT_TRUE(mavros_msgs::mavlink::convert(wire, result));
  return result;
}
}  // namespace

TEST(HitlActuatorAdapter, DisabledAndEnabledDefaultsAreSafe)
{
  EXPECT_NO_THROW(std::make_shared<HitlActuatorAdapter>());
  rclcpp::NodeOptions unsafe;
  unsafe.parameter_overrides({rclcpp::Parameter("enable_output", true)});
  EXPECT_THROW(std::make_shared<HitlActuatorAdapter>(unsafe), std::invalid_argument);
  auto node = std::make_shared<HitlActuatorAdapter>(Enabled());
  EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("left_channel", 2)).successful);
}

TEST(HitlActuatorAdapter, MalformedWiringAndMappingCannotEnable)
{
  for (const auto &parameter : {
      rclcpp::Parameter("left_channel", 16), rclcpp::Parameter("left_channel", 1),
      rclcpp::Parameter("right_sign", 0), rclcpp::Parameter("fcu_system", 0),
      rclcpp::Parameter("max_gap_ms", 201), rclcpp::Parameter("use_sim_time", true),
      rclcpp::Parameter("command_topic", "/real/actuator"),
      rclcpp::Parameter("guard_state_topic", "/different/devices/hitl/state")}) {
    auto options = Enabled();
    auto parameters = options.parameter_overrides();
    for (auto &p : parameters)
      if (p.get_name() == parameter.get_name()) p = parameter;
    if (std::none_of(parameters.begin(), parameters.end(),
      [&](const auto &p) {return p.get_name() == parameter.get_name();}))
      parameters.push_back(parameter);
    options.parameter_overrides(parameters);
    EXPECT_THROW(std::make_shared<HitlActuatorAdapter>(options), std::invalid_argument);
  }
}

TEST(HitlActuatorAdapter, CachedPreStartupInactiveStateCannotPrimeSession)
{
  auto observer = std::make_shared<rclcpp::Node>("actuator_baseline_observer");
  const auto qos = rclcpp::QoS(1).reliable().transient_local();
  auto publisher = observer->create_publisher<usv_px4_hitl::msg::HitlGuardState>(
    "/test/devices/hitl/state", qos);
  usv_px4_hitl::msg::HitlGuardState old;
  old.header.stamp = observer->now();
  publisher->publish(old);
  auto adapter = std::make_shared<HitlActuatorAdapter>(Enabled());
  usv_px4_hitl::msg::HitlActuatorState latest;
  unsigned reports = 0;
  auto sub = observer->create_subscription<usv_px4_hitl::msg::HitlActuatorState>(
    "/test/devices/hitl/adapter_state", qos,
    [&](usv_px4_hitl::msg::HitlActuatorState::ConstSharedPtr message) {
      latest = *message; ++reports;
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(observer); executor.add_node(adapter);
  auto wait = [&](auto predicate) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (std::chrono::steady_clock::now() < deadline) {
      executor.spin_some();
      if (predicate()) return true;
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return false;
  };
  ASSERT_TRUE(wait([&]() {return reports > 0;}));
  EXPECT_FALSE(latest.baseline_ready);
  EXPECT_FALSE(latest.bound);
  auto fresh = old;
  fresh.header.stamp = observer->now();
  publisher->publish(fresh);
  ASSERT_TRUE(wait([&]() {return latest.baseline_ready;}));
  EXPECT_FALSE(latest.bound);
  (void)sub;
}

TEST(HitlActuatorProtocol, CrcIdentityMetadataAndPayloadAreValidated)
{
  using Packet = mavlink::common::msg::HIL_ACTUATOR_CONTROLS;
  const auto input = Encoded();
  Packet decoded{};
  ASSERT_TRUE(DecodeHitlMavlink(input, decoded));
  EXPECT_EQ(decoded.time_usec, 1234567u);
  EXPECT_FLOAT_EQ(decoded.controls[0], -0.25f);
  EXPECT_FLOAT_EQ(decoded.controls[1], 0.5f);
  EXPECT_EQ(decoded.flags, 0u);
  for (int fault = 0; fault < 6; ++fault) {
    auto corrupt = input;
    if (fault == 0) corrupt.checksum ^= 1;
    if (fault == 1) corrupt.msgid = 0;
    if (fault == 2) corrupt.payload64.pop_back();
    if (fault == 3) corrupt.incompat_flags = 2;
    if (fault == 4) corrupt.signature.push_back(0);
    if (fault == 5) corrupt.framing_status = mavros_msgs::msg::Mavlink::FRAMING_BAD_CRC;
    EXPECT_FALSE(DecodeHitlMavlink(corrupt, decoded));
  }
}

int main(int argc, char **argv)
{
  setenv("ROS_DOMAIN_ID", std::to_string(120 + getpid() % 80).c_str(), 1);
  setenv("ROS_LOCALHOST_ONLY", "1", 1);
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
