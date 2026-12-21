cmake_minimum_required(VERSION 3.16)
project(usv_px4_hitl)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(gz-sim8 REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)
find_package(gz-transport13 REQUIRED)
find_package(gz-msgs10 REQUIRED)
find_package(gz-math7 REQUIRED)
find_package(vrx_gz REQUIRED)
find_package(usv_vessel_devices REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(libmavconn REQUIRED)
find_package(mavlink REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/HitlActuatorState.msg"
  "msg/HitlGuardState.msg"
  "msg/HitlSensorHealth.msg"
  "msg/HitlThrustCommand.msg"
  "srv/SetHitlSession.srv"
  DEPENDENCIES std_msgs
)
rosidl_get_typesupport_target(typesupport ${PROJECT_NAME} rosidl_typesupport_cpp)

add_library(HitlThrusterTilt SHARED src/HitlThrusterTilt.cc)
target_include_directories(HitlThrusterTilt PRIVATE include ${vrx_gz_DIR}/../../../include)
ament_target_dependencies(HitlThrusterTilt rclcpp std_msgs usv_vessel_devices
  mavros_msgs libmavconn mavlink)
target_link_libraries(HitlThrusterTilt gz-sim8::gz-sim8 gz-plugin2::register
  gz-transport13::gz-transport13 gz-msgs10::gz-msgs10 vrx_gz::Waves ${typesupport})

add_executable(hitl_gps_adapter src/HitlGpsAdapter.cc)
target_include_directories(hitl_gps_adapter PRIVATE include)
ament_target_dependencies(hitl_gps_adapter rclcpp mavros_msgs libmavconn mavlink)
target_link_libraries(hitl_gps_adapter gz-transport13::gz-transport13 gz-msgs10::gz-msgs10
  gz-math7::gz-math7 ${typesupport})

add_executable(hitl_actuator_adapter src/HitlActuatorAdapter.cc)
target_include_directories(hitl_actuator_adapter PRIVATE include)
ament_target_dependencies(hitl_actuator_adapter rclcpp mavros_msgs libmavconn mavlink)
target_link_libraries(hitl_actuator_adapter ${typesupport})

add_executable(hitl_mavlink_bridge src/HitlMavlinkBridge.cc)
target_include_directories(hitl_mavlink_bridge PRIVATE include)
ament_target_dependencies(hitl_mavlink_bridge rclcpp mavros_msgs libmavconn mavlink)
target_link_libraries(hitl_mavlink_bridge ${typesupport})

add_library(HitlRealtimePacer SHARED src/HitlRealtimePacer.cc)
target_link_libraries(HitlRealtimePacer gz-sim8::gz-sim8 gz-plugin2::register)

install(TARGETS HitlThrusterTilt HitlRealtimePacer LIBRARY DESTINATION lib)
install(TARGETS hitl_gps_adapter hitl_actuator_adapter hitl_mavlink_bridge
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})
install(DIRECTORY config description docs DESTINATION share/${PROJECT_NAME})
ament_python_install_package(usv_px4_hitl_config)
ament_environment_hooks(env-hooks/px4_hitl.dsv.in)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_gtest(test_hitl_topic_only_discovery test/test_hitl_topic_only_discovery.cc)
  target_include_directories(test_hitl_topic_only_discovery PRIVATE include)
  add_executable(hitl_service_discovery_source test/hitl_service_discovery_source.cc)
  target_link_libraries(hitl_service_discovery_source
    gz-transport13::gz-transport13 gz-msgs10::gz-msgs10)
  ament_add_pytest_test(test_hitl_sensor_discovery test/test_hitl_sensor_discovery.py
    TIMEOUT 45 ENV "USV_HITL_DISCOVERY_SOURCE=$<TARGET_FILE:hitl_service_discovery_source>")
  ament_add_gtest(test_hitl_actuator_stream test/test_hitl_actuator_stream.cc)
  target_include_directories(test_hitl_actuator_stream PRIVATE include)
  ament_add_gtest(test_hitl_actuator_adapter test/test_hitl_actuator_adapter.cc)
  target_include_directories(test_hitl_actuator_adapter PRIVATE include)
  ament_target_dependencies(test_hitl_actuator_adapter rclcpp mavros_msgs libmavconn mavlink)
  target_link_libraries(test_hitl_actuator_adapter ${typesupport})
  ament_add_gtest(test_hitl_lease_guard test/test_hitl_lease_guard.cc)
  target_include_directories(test_hitl_lease_guard PRIVATE include)
  ament_add_gtest(test_hitl_guard_config test/test_hitl_guard_config.cc)
  target_include_directories(test_hitl_guard_config PRIVATE include)
  ament_target_dependencies(test_hitl_guard_config rclcpp mavros_msgs libmavconn mavlink)
  target_link_libraries(test_hitl_guard_config gz-sim8::gz-sim8 ${typesupport})
  ament_add_gtest(test_hitl_core test/test_hitl_core.cc)
  target_include_directories(test_hitl_core PRIVATE include)
  ament_target_dependencies(test_hitl_core mavros_msgs libmavconn mavlink)
  ament_add_gtest(test_hitl_gps_adapter test/test_hitl_gps_adapter.cc)
  target_include_directories(test_hitl_gps_adapter PRIVATE include)
  ament_target_dependencies(test_hitl_gps_adapter rclcpp mavros_msgs libmavconn mavlink)
  target_link_libraries(test_hitl_gps_adapter gz-transport13::gz-transport13 gz-msgs10::gz-msgs10
    gz-math7::gz-math7 ${typesupport})
  ament_add_pytest_test(test_hitl_gps_router test/test_hitl_gps_router.py TIMEOUT 45)
  ament_add_pytest_test(test_hitl_mavlink_bridge test/test_hitl_mavlink_bridge.py TIMEOUT 30)
  ament_add_pytest_test(test_hitl_guard_simulation test/test_hitl_guard_simulation.py TIMEOUT 90)
  ament_add_pytest_test(test_hitl_actuator_simulation test/test_hitl_actuator_simulation.py TIMEOUT 120)
  ament_add_pytest_test(test_hitl_vessel_simulation test/test_hitl_vessel_simulation.py TIMEOUT 180)
  ament_add_pytest_test(test_hitl_config test/test_hitl_config.py TIMEOUT 20)
endif()
ament_export_dependencies(rosidl_default_runtime)
ament_package()
