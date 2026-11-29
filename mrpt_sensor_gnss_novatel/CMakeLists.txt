cmake_minimum_required(VERSION 3.5)
project(mrpt_sensor_gnss_novatel)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(mrpt_sensorlib REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(novatel_oem6_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

find_package(mrpt_msgs REQUIRED)
find_package(mrpt_libros_bridge REQUIRED)
find_package(mrpt_hwdrivers REQUIRED)

###########
## Build ##
###########

## Declare a cpp executable
add_executable(${PROJECT_NAME}_node
  src/${PROJECT_NAME}_node.cpp
  src/NtripForwarder.cpp
)

target_link_libraries(
  ${PROJECT_NAME}_node
  rclcpp::rclcpp
  rclcpp_components::component
  mrpt_sensorlib::mrpt_sensorlib
  mrpt_libros_bridge::mrpt_libros_bridge
  mrpt::mrpt_hwdrivers
  mrpt_msgs::mrpt_msgs_library
  tf2::tf2
  tf2_ros::tf2_ros
  tf2_geometry_msgs::tf2_geometry_msgs
  novatel_oem6_msgs::novatel_oem6_msgs_library
  ${nav_msgs_TARGETS}
)

#############
## Install ##
#############

install(TARGETS ${PROJECT_NAME}_node
	DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # uncomment the line when a copyright and license is not present in all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # uncomment the line when this package is not in a git repo
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
