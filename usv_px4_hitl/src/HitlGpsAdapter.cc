// Copyright 2026 CCZH Vessel Algorithm Team
// Licensed under the Apache License, Version 2.0.
#include <exception>
#include <iostream>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include "usv_px4_hitl/HitlGpsAdapter.hh"
#include "usv_px4_hitl/HitlTopicOnlyDiscovery.hh"

int main(int argc, char **argv)
{
  try {
    // Only this executable's unused service plane is isolated, before the first
    // Gazebo Node. The simulation's message/service discovery is not modified.
    usv_px4_hitl::HitlTopicOnlyDiscovery discovery;
    rclcpp::init(argc, argv);
    RCLCPP_INFO(rclcpp::get_logger("hitl_gps_adapter"),
      "Gazebo topic-only process: private service discovery port=%u; "
      "message discovery and sensor deadlines unchanged", discovery.Port());
    rclcpp::spin(std::make_shared<usv_px4_hitl::HitlGpsAdapter>());
    rclcpp::shutdown();
  } catch (const std::exception &e) {
    std::cerr << "hitl_gps_adapter: " << e.what() << '\n';
    if (rclcpp::ok()) rclcpp::shutdown();
    return 1;
  }
  return 0;
}
