cmake_minimum_required(VERSION 3.8)
project(edubot_bringup)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(pluginlib REQUIRED)
add_library(edubot_detour_layer SHARED src/detour_obstacle_layer.cpp)
ament_target_dependencies(edubot_detour_layer rclcpp nav2_costmap_2d pluginlib)
pluginlib_export_plugin_description_file(nav2_costmap_2d detour_plugins.xml)
install(TARGETS edubot_detour_layer LIBRARY DESTINATION lib)

install(DIRECTORY
  launch config rviz
  DESTINATION share/${PROJECT_NAME}
)


install(PROGRAMS scripts/costmap_safety_node.py scripts/wait_for_sim_tf.py scripts/clock_guard.py scripts/wait_for_nav_data.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
