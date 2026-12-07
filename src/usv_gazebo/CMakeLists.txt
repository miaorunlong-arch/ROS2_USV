cmake_minimum_required(VERSION 3.8)
project(usv_gazebo)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  worlds
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/usv_kinematic_driver.py
  scripts/spawn_usv_retry.py
  scripts/wamv_thrust_controller.py
  scripts/wamv_jazzy_thrust_controller.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
