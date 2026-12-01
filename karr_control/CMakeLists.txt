cmake_minimum_required(VERSION 3.16)
project(karr_control LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Wno-psabi)   # -Wno-psabi: GCC ABI note on arm64
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

# ROS-free core: limits + kinematics (unit tested, reused by the real robot's adapter later)
add_library(karr_control_core src/kinematics.cpp src/limits.cpp)
target_include_directories(karr_control_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)

add_executable(drive_node src/drive_node.cpp)
target_link_libraries(drive_node karr_control_core rclcpp::rclcpp tf2_ros::tf2_ros
  ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS} ${sensor_msgs_TARGETS} ${std_msgs_TARGETS})

install(TARGETS karr_control_core EXPORT export_karr_control ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
install(TARGETS drive_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch urdf DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_karr_control test/test_kinematics.cpp test/test_limits.cpp)
  target_link_libraries(test_karr_control karr_control_core)
endif()

ament_export_targets(export_karr_control)
ament_package()
