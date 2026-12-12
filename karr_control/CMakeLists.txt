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
find_package(rclcpp_components REQUIRED)

# ROS-free core: limits + kinematics (unit tested, reused by the real robot's adapter later)
add_library(karr_control_core src/kinematics.cpp src/limits.cpp)
set_target_properties(karr_control_core PROPERTIES POSITION_INDEPENDENT_CODE ON)  # linked into the component .so
target_include_directories(karr_control_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)

# karr_drive as a component (karr_control::DriveNode) + the standalone `drive_node` executable generated from it
add_library(drive_component SHARED src/drive_node.cpp)
target_link_libraries(drive_component karr_control_core rclcpp::rclcpp rclcpp_components::component tf2_ros::tf2_ros
  ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS} ${sensor_msgs_TARGETS} ${std_msgs_TARGETS})
rclcpp_components_register_node(drive_component PLUGIN "karr_control::DriveNode" EXECUTABLE drive_node)

install(TARGETS karr_control_core EXPORT export_karr_control ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
install(TARGETS drive_component ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch urdf DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/steering_trim.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_karr_control test/test_kinematics.cpp test/test_limits.cpp)
  target_link_libraries(test_karr_control karr_control_core)
endif()

ament_export_targets(export_karr_control)
ament_package()
