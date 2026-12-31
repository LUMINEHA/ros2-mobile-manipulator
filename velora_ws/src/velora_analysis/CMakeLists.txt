cmake_minimum_required(VERSION 3.8)
project(velora_analysis)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/robot_model.py scripts/charts.py scripts/stability_study.py scripts/tipping_test.py
                 scripts/mission_report.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_stability test/test_stability.py)
endif()

ament_package()
