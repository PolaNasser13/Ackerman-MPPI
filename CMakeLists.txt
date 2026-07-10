cmake_minimum_required(VERSION 3.8)
project(MPPI_Ackerman)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(pluginlib REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_bt_navigator REQUIRED)
find_package(nav2_behavior_tree REQUIRED)

include_directories(include)

# BT plugin: angled_backup_action
add_library(angled_backup_bt_node SHARED src/angled_backup_action.cpp)
ament_target_dependencies(angled_backup_bt_node
  rclcpp nav2_bt_navigator nav2_behavior_tree pluginlib)

# Costmap plugin: bev_layer
add_library(bev_layer SHARED src/bev_layer.cpp)
ament_target_dependencies(bev_layer
  rclcpp nav2_costmap_2d nav_msgs pluginlib)

install(TARGETS angled_backup_bt_node bev_layer
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

install(DIRECTORY include/
  DESTINATION include)

install(PROGRAMS
  scripts/rear_sector_scan_filter.py
  scripts/generate_bev_grid.py
  scripts/bev_costmap_node.py
  src/odom_to_tf.py
  src/ackermann_controller_node.py
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY
  launch
  config
  behavior_trees
  rviz
  urdf
  worlds
  maps
  meshes
  DESTINATION share/${PROJECT_NAME})

install(FILES bt_plugins.xml bev_costmap_plugins.xml
  DESTINATION share/${PROJECT_NAME})

pluginlib_export_plugin_description_file(MPPI_Ackerman bt_plugins.xml)
pluginlib_export_plugin_description_file(nav2_costmap_2d bev_costmap_plugins.xml)

ament_package()
