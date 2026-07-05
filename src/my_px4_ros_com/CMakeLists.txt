cmake_minimum_required(VERSION 3.8)
project(my_px4_ros_com)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# ── custom ROS2 interfaces ─────────────────────────────────
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Waypoint.msg"
  "srv/WaypointMission.srv"
)

# offboard waypoint navigation executable
add_executable(offboard_waypoint src/offboard_waypoint.cpp)
ament_target_dependencies(offboard_waypoint rclcpp px4_msgs)

# TF broadcaster executable
add_executable(tf_broadcaster src/tf_broadcaster.cpp)
ament_target_dependencies(tf_broadcaster rclcpp px4_msgs tf2_ros tf2 geometry_msgs)

# Waypoint controller — service server, subscribes PX4 topics
add_executable(waypoint_controller src/waypoint_controller.cpp)
ament_target_dependencies(waypoint_controller rclcpp px4_msgs)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(waypoint_controller ${cpp_typesupport_target})

# Waypoint publisher — service client, no PX4 dependency
add_executable(waypoint_publisher src/waypoint_publisher.cpp)
ament_target_dependencies(waypoint_publisher rclcpp)
target_link_libraries(waypoint_publisher ${cpp_typesupport_target})

# install executables
install(TARGETS
  offboard_waypoint
  tf_broadcaster
  waypoint_controller
  waypoint_publisher
  DESTINATION lib/${PROJECT_NAME}
)

# install launch files
install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
