#include <chrono>
#include <cstdlib>
#include <string>
#include <thread>
#include <unistd.h>
#include <gtest/gtest.h>
#include <gz/msgs/navsat.pb.h>
#include <gz/transport/Node.hh>
#include <rclcpp/rclcpp.hpp>
#include <mavconn/interface.hpp>
#include "usv_px4_hitl/HitlGpsAdapter.hh"

using namespace std::chrono_literals;
using usv_px4_hitl::HitlGpsAdapter;

TEST(HitlGpsAdapter, EnabledConfigurationMustBeExplicit)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({rclcpp::Parameter("enable_output", true)});
  EXPECT_THROW(std::make_shared<HitlGpsAdapter>(options), std::invalid_argument);
  EXPECT_NO_THROW(std::make_shared<HitlGpsAdapter>());
}

TEST(HitlGpsAdapter, IsolatedGazeboToRosAndDuplicateTimestampLatch)
{
  const auto suffix = std::to_string(getpid());
  const auto gzTopic = "/hitl_gps_test_" + suffix;
  const auto rosTopic = "/hitl_gps_sink_" + suffix;
  rclcpp::NodeOptions options;
  options.parameter_overrides({
    rclcpp::Parameter("enable_output", true),
    rclcpp::Parameter("gazebo_navsat_topic", gzTopic),
    rclcpp::Parameter("mavlink_sink_topic", rosTopic),
    rclcpp::Parameter("source_system", 42),
    rclcpp::Parameter("source_component", 190),
    rclcpp::Parameter("navsat_to_msl_offset_m", 1.25),
    rclcpp::Parameter("max_gap_ms", 1000),
    rclcpp::Parameter("max_clock_drift_ms", 500),
  });
  auto adapter = std::make_shared<HitlGpsAdapter>(options);
  auto observer = std::make_shared<rclcpp::Node>("hitl_gps_test_observer");
  mavros_msgs::msg::Mavlink received;
  unsigned count = 0;
  auto sub = observer->create_subscription<mavros_msgs::msg::Mavlink>(
    rosTopic, rclcpp::QoS(10).best_effort(), [&](mavros_msgs::msg::Mavlink::ConstSharedPtr m) {
      received = *m; ++count;
    });
  (void)sub;
  gz::transport::Node gz;
  auto pub = gz.Advertise<gz::msgs::NavSat>(gzTopic);
  ASSERT_TRUE(pub);
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(adapter); exec.add_node(observer);
  const auto start = std::chrono::steady_clock::now();
  gz::msgs::NavSat msg;
  msg.set_latitude_deg(34.69212); msg.set_longitude_deg(119.481403);
  msg.set_altitude(1.25); msg.set_velocity_north(0.2);
  msg.set_velocity_east(-0.1); msg.set_velocity_up(0.05);

  // Monotonic timestamps track wall reception until both middleware endpoints
  // discover each other. No physical FCU or serial port is opened.
  while (count == 0 && std::chrono::steady_clock::now() - start < 8s) {
    const auto elapsed = std::chrono::steady_clock::now() - start;
    const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(elapsed).count();
    auto stamp = msg.mutable_header()->mutable_stamp();
    stamp->set_sec(1 + ns / 1000000000LL);
    stamp->set_nsec(ns % 1000000000LL);
    pub.Publish(msg);
    exec.spin_some();
    std::this_thread::sleep_for(20ms);
  }
  ASSERT_GT(count, 0u);
  EXPECT_EQ(received.msgid, 113u);
  EXPECT_EQ(received.sysid, 42);
  EXPECT_EQ(received.compid, 190);
  mavlink::mavlink_message_t wire{};
  ASSERT_TRUE(mavros_msgs::mavlink::convert(received, wire));
  mavlink::common::msg::HIL_GPS gps{};
  mavlink::MsgMap map(wire); gps.deserialize(map);
  EXPECT_EQ(gps.vn, 20); EXPECT_EQ(gps.ve, -10); EXPECT_EQ(gps.vd, -5);
  EXPECT_EQ(gps.alt, 2500);

  // A duplicate sample must latch the mapper off; subsequent fresh stamps
  // cannot silently restart publication.
  for (int i = 0; i < 10; ++i) {
    pub.Publish(msg); exec.spin_some(); std::this_thread::sleep_for(20ms);
  }
  exec.spin_some();
  const auto atFault = count;
  for (int i = 0; i < 20; ++i) {
    msg.mutable_header()->mutable_stamp()->set_nsec(
      (msg.header().stamp().nsec() + 1000000) % 1000000000);
    pub.Publish(msg); exec.spin_some(); std::this_thread::sleep_for(20ms);
  }
  exec.spin_some();
  EXPECT_EQ(count, atFault);
  exec.remove_node(observer); exec.remove_node(adapter);
}

int main(int argc, char **argv)
{
  const std::string domain = std::to_string(120 + getpid() % 80);
  const std::string partition = "hitl_test_" + std::to_string(getpid());
  setenv("ROS_DOMAIN_ID", domain.c_str(), 1);
  setenv("ROS_LOCALHOST_ONLY", "1", 1);
  setenv("GZ_PARTITION", partition.c_str(), 1);
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
