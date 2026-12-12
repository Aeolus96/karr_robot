cmake_minimum_required(VERSION 3.16)
project(karr_hardware LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Wno-psabi)
endif()

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

add_library(karr_hardware SHARED src/socketcan.cpp src/odrive_system.cpp src/robstride_system.cpp)
target_include_directories(karr_hardware PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_link_libraries(karr_hardware PUBLIC
  hardware_interface::hardware_interface pluginlib::pluginlib rclcpp::rclcpp rclcpp_lifecycle::rclcpp_lifecycle)
pluginlib_export_plugin_description_file(hardware_interface karr_hardware.xml)

install(TARGETS karr_hardware EXPORT export_karr_hardware
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY urdf config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS tools/fake_can_devices.py tools/robstride_tool.py tools/odrive_tool.py tools/odrive_sweep.py tools/plot_sweep.py tools/robstride_sweep.py tools/plot_steer_sweep.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_protocols test/test_protocols.cpp)
  target_include_directories(test_protocols PRIVATE include)
endif()

ament_export_targets(export_karr_hardware HAS_LIBRARY_TARGET)
ament_export_dependencies(hardware_interface pluginlib rclcpp rclcpp_lifecycle)
ament_package()
