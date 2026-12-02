cmake_minimum_required(VERSION 3.8)
project(karr_gazebo)

find_package(ament_cmake REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

# Site worlds are generated from small committed inputs (site/<name>/) because the terrain meshes are tens of MB.
set(SITES igvc_ou)
set(GEN ${CMAKE_CURRENT_BINARY_DIR}/generated)
foreach(site ${SITES})
  file(GLOB site_inputs ${CMAKE_CURRENT_SOURCE_DIR}/site/${site}/*)
  add_custom_command(
    OUTPUT ${GEN}/worlds/${site}.sdf
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/build_site.py ${site} --out ${GEN}
    DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/tools/build_site.py ${CMAKE_CURRENT_SOURCE_DIR}/scripts/daylight.py ${site_inputs}
    COMMENT "Generating Gazebo site ${site}")
  list(APPEND site_outputs ${GEN}/worlds/${site}.sdf)
endforeach()
add_custom_target(sites ALL DEPENDS ${site_outputs})

install(DIRECTORY config launch models rviz urdf worlds courses
  DESTINATION share/${PROJECT_NAME} PATTERN "local" EXCLUDE)     # courses/local: your copies (git-ignored)
install(DIRECTORY ${GEN}/models ${GEN}/worlds
  DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/course_manager.py scripts/course_tool.py scripts/set_time.py scripts/daylight.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
