cmake_minimum_required(VERSION 3.8)
project(airo_swerve_bringup)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
install(DIRECTORY launch config udev DESTINATION share/${PROJECT_NAME})

# 상태 모니터: 터미널에 AIRO READY / ERROR 배너
ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/bringup_monitor DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_config_consistency test/test_config_consistency.py TIMEOUT 60)
  ament_add_pytest_test(test_monitor test/test_monitor.py TIMEOUT 60)
endif()

ament_package()
