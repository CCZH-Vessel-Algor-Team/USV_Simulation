// Copyright 2026 CCZH Vessel Algorithm Team
// Licensed under the Apache License, Version 2.0.
#include "usv_px4_hitl/HitlActuatorAdapter.hh"

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<usv_px4_hitl::HitlActuatorAdapter>());
  } catch (const std::exception &error) {
    RCLCPP_ERROR(rclcpp::get_logger("hitl_actuator_adapter"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
