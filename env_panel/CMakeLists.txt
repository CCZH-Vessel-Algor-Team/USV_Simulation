cmake_minimum_required(VERSION 3.8)
project(env_panel)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Enable Qt MOC for classes using Q_OBJECT.
set(CMAKE_AUTOMOC ON)
set(CMAKE_INCLUDE_CURRENT_DIR ON)

find_package(ament_cmake REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Core Widgets)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rviz_common REQUIRED)
find_package(rviz_default_plugins REQUIRED)
find_package(rviz_rendering REQUIRED)
find_package(pluginlib REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(ros_gz_interfaces REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(std_srvs REQUIRED)
find_package(usv_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)

add_library(${PROJECT_NAME} SHARED
  include/env_panel/vrx_env_panel.hpp
  include/env_panel/dynamic_ship_panel.hpp
  include/env_panel/dynamic_ship_tool.hpp
  include/env_panel/storm_field_panel.hpp
  include/env_panel/storm_point_tool.hpp
  include/env_panel/static_buoy_panel.hpp
  include/env_panel/static_buoy_point_tool.hpp
  src/vrx_env_panel.cpp
  src/dynamic_ship_panel.cpp
  src/dynamic_ship_tool.cpp
  src/storm_field_panel.cpp
  src/storm_point_tool.cpp
  src/static_buoy_panel.cpp
  src/static_buoy_point_tool.cpp
  include/env_panel/cpu_panel.hpp
  src/cpu_panel.cpp
  include/env_panel/radar_panel.hpp
  src/radar_panel.cpp
  include/env_panel/usv_view_panel.hpp
  src/usv_view_panel.cpp
  include/env_panel/own_ship_status_panel.hpp
  src/own_ship_status_panel.cpp
  src/history_path_panel.cpp
)

target_include_directories(${PROJECT_NAME}
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  rviz_common
  rviz_default_plugins
  rviz_rendering
  pluginlib
  std_msgs
  geometry_msgs
  sensor_msgs
  nav_msgs
  ros_gz_interfaces
  rcl_interfaces
  std_srvs
  usv_interfaces
)

target_link_libraries(${PROJECT_NAME}
  Qt5::Core
  Qt5::Widgets
)

add_executable(hull_draft_publisher
  src/hull_draft_node.cpp
)

ament_target_dependencies(hull_draft_publisher
  rclcpp
  nav_msgs
  usv_interfaces
)

pluginlib_export_plugin_description_file(rviz_common plugin_description.xml)

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS hull_draft_publisher
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(FILES plugin_description.xml
  DESTINATION share/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  foreach(test_name IN ITEMS test_target_list test_panel_interaction)
    ament_add_gtest(${test_name} test/${test_name}.cpp test/test_main.cpp
      SKIP_LINKING_MAIN_LIBRARIES)
    target_link_libraries(${test_name} ${PROJECT_NAME} Qt5::Widgets)
    set_tests_properties(${test_name} PROPERTIES ENVIRONMENT "QT_QPA_PLATFORM=offscreen")
  endforeach()
  ament_add_gtest(dynamic_ship_panel_test test/dynamic_ship_panel_test.cpp)
  ament_target_dependencies(dynamic_ship_panel_test rclcpp rviz_common std_msgs usv_interfaces)
  target_link_libraries(dynamic_ship_panel_test ${PROJECT_NAME} Qt5::Widgets)
  set_tests_properties(dynamic_ship_panel_test PROPERTIES
    ENVIRONMENT "QT_QPA_PLATFORM=offscreen;ROS_DOMAIN_ID=175")
  ament_add_gtest(test_history_path_panel test/test_history_path_panel.cpp
    SKIP_LINKING_MAIN_LIBRARIES)
  target_link_libraries(test_history_path_panel ${PROJECT_NAME} Qt5::Widgets)
  set_tests_properties(test_history_path_panel PROPERTIES
    ENVIRONMENT "QT_QPA_PLATFORM=offscreen;ROS_DOMAIN_ID=219;ROS_LOCALHOST_ONLY=1")
endif()

ament_package()
