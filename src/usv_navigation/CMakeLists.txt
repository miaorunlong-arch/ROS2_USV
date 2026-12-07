cmake_minimum_required(VERSION 3.8)
project(usv_navigation)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  behavior_trees
  config
  launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/send_waypoints.py
  scripts/send_path.py
  scripts/dynamic_obstacle.py
  scripts/rviz_goal_bridge.py
  scripts/send_path_wamv.py
  scripts/rviz_goal_bridge_wamv.py
  scripts/dynamic_obstacle_jazzy.py
  scripts/static_obstacles_jazzy.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
