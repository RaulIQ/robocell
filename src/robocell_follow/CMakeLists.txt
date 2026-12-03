cmake_minimum_required(VERSION 3.16)
project(robocell_follow)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_mppi_controller REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)

find_package(behaviortree_cpp REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

add_library(robocell_follow_pose SHARED at_pose.cpp)
target_compile_features(robocell_follow_pose PRIVATE cxx_std_17)
target_compile_definitions(robocell_follow_pose PRIVATE BT_PLUGIN_EXPORT)
ament_target_dependencies(robocell_follow_pose behaviortree_cpp geometry_msgs nav2_util nav_msgs rclcpp
  tf2 tf2_geometry_msgs tf2_ros)
install(TARGETS robocell_follow_pose DESTINATION lib)

add_library(robocell_follow SHARED target.cpp)
target_compile_features(robocell_follow PRIVATE cxx_std_17)
ament_target_dependencies(robocell_follow geometry_msgs nav2_mppi_controller pluginlib rclcpp)
pluginlib_export_plugin_description_file(nav2_mppi_controller critics.xml)
install(TARGETS robocell_follow DESTINATION lib)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_view test/view.cpp)
  if(TARGET test_view)
    target_include_directories(test_view PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
  endif()
endif()

ament_package()
