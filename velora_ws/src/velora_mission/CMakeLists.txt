cmake_minimum_required(VERSION 3.8)
project(velora_mission)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/mission.py scripts/arm_kinematics.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_arm_and_wings test/test_arm_and_wings.py)
endif()

ament_package()
