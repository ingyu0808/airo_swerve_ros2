cmake_minimum_required(VERSION 3.8)
project(airo_swerve_base)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)

set(DEPS
  diagnostic_msgs
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  std_srvs
)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
foreach(dep ${DEPS})
  find_package(${dep} REQUIRED)
endforeach()

# ROS 의존 없는 프로토콜·통신 라이브러리
add_library(airo_swerve_protocols SHARED src/rmd_protocol.cpp src/md_protocol.cpp src/transports.cpp)
target_link_libraries(airo_swerve_protocols ${CMAKE_DL_LIBS})
target_include_directories(airo_swerve_protocols PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

add_library(swerve_system_hardware SHARED src/swerve_system_hardware.cpp)
target_link_libraries(swerve_system_hardware airo_swerve_protocols)
ament_target_dependencies(swerve_system_hardware ${DEPS})
pluginlib_export_plugin_description_file(hardware_interface airo_swerve_base.xml)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS airo_swerve_protocols swerve_system_hardware
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

# Python: 모터 설정·점검 도구 (rmd_setup: RMD 조향, md_setup: MD400T 구동)
ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS
  scripts/rmd_setup
  scripts/md_setup
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_gtest(test_protocols test/test_protocols.cpp)
  target_link_libraries(test_protocols airo_swerve_protocols)
  ament_add_pytest_test(test_python_protocols test/test_python_protocols.py TIMEOUT 60)
endif()

ament_export_include_directories(include)
ament_export_libraries(airo_swerve_protocols swerve_system_hardware)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${DEPS})
ament_package()
