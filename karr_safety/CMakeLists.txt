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
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(diagnostic_msgs REQUIRED)

add_executable(safety_supervisor src/safety_supervisor.cpp)
target_link_libraries(safety_supervisor rclcpp::rclcpp
  ${std_msgs_TARGETS} ${std_srvs_TARGETS} ${diagnostic_msgs_TARGETS})

install(TARGETS safety_supervisor DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
ament_package()
