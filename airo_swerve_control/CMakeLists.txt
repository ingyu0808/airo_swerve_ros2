cmake_minimum_required(VERSION 3.8)
project(airo_swerve_control)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)

set(DEPS
  controller_interface
  geometry_msgs
  hardware_interface
  nav_msgs
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
  tf2_msgs
)
find_package(ament_cmake REQUIRED)
foreach(dep ${DEPS})
  find_package(${dep} REQUIRED)
endforeach()

# ROS 의존 없는 기구학
add_library(swerve_kinematics SHARED src/swerve_kinematics.cpp)
target_include_directories(swerve_kinematics PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

add_library(swerve_drive_controller SHARED src/swerve_drive_controller.cpp)
target_link_libraries(swerve_drive_controller swerve_kinematics)
ament_target_dependencies(swerve_drive_controller ${DEPS})
target_compile_definitions(swerve_drive_controller PRIVATE "_USE_MATH_DEFINES")
pluginlib_export_plugin_description_file(controller_interface airo_swerve_control.xml)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS swerve_kinematics swerve_drive_controller
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(controller_manager REQUIRED)
  find_package(ros2_control_test_assets REQUIRED)
  ament_add_gtest(test_swerve_kinematics test/test_swerve_kinematics.cpp)
  target_link_libraries(test_swerve_kinematics swerve_kinematics)
  ament_add_gtest(test_swerve_drive_controller test/test_swerve_drive_controller.cpp)
  target_link_libraries(test_swerve_drive_controller swerve_drive_controller)
  ament_target_dependencies(test_swerve_drive_controller controller_manager ros2_control_test_assets ${DEPS})
endif()

ament_export_include_directories(include)
ament_export_libraries(swerve_kinematics swerve_drive_controller)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${DEPS})
ament_package()
