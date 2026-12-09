cmake_minimum_required(VERSION 3.16)
project(karr_safety LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Wno-psabi)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(diagnostic_msgs REQUIRED)

# Component library: load into a container, or run standalone with the generated `safety_supervisor` executable
add_library(safety_supervisor_component SHARED src/safety_supervisor.cpp)
target_link_libraries(safety_supervisor_component
  rclcpp::rclcpp rclcpp_components::component rclcpp_lifecycle::rclcpp_lifecycle
  ${lifecycle_msgs_TARGETS} ${std_msgs_TARGETS} ${std_srvs_TARGETS} ${diagnostic_msgs_TARGETS})
rclcpp_components_register_node(safety_supervisor_component
  PLUGIN "karr_safety::SafetySupervisor" EXECUTABLE safety_supervisor)

install(TARGETS safety_supervisor_component ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_safety_supervisor test/test_safety_supervisor.cpp TIMEOUT 60)
  target_compile_definitions(test_safety_supervisor PRIVATE
    KARR_SAFETY_COMPONENT_LIB="$<TARGET_FILE:safety_supervisor_component>")
  target_link_libraries(test_safety_supervisor rclcpp::rclcpp rclcpp_components::component
    rclcpp_lifecycle::rclcpp_lifecycle ${std_msgs_TARGETS} ${std_srvs_TARGETS} ${lifecycle_msgs_TARGETS})
  add_dependencies(test_safety_supervisor safety_supervisor_component)
endif()

ament_package()
