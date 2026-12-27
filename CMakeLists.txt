cmake_minimum_required(VERSION 3.28)
project(sobits_teleop)

# require C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(sobits_interfaces REQUIRED)
find_package(urdf REQUIRED)
find_package(control_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(orocos_kdl REQUIRED)

# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

include_directories(
  include
)

add_library(sobits_teleop_components SHARED src/sobits_teleop.cpp)
ament_target_dependencies(
  sobits_teleop_components
  rclcpp
  rclcpp_action
  rclcpp_components
  std_msgs
  sensor_msgs
  trajectory_msgs
  geometry_msgs
  tf2_ros
  tf2_msgs
  tf2_geometry_msgs
  sobits_interfaces
  urdf
)
rclcpp_components_register_node(sobits_teleop_components
  PLUGIN "sobits_teleop::SOBITSTeleop"
  EXECUTABLE sobits_teleop
)

add_library(moveit_arm_controller_components SHARED src/moveit_arm_controller.cpp)
ament_target_dependencies(
  moveit_arm_controller_components
  rclcpp
  rclcpp_action
  rclcpp_components
  std_msgs
  trajectory_msgs
  geometry_msgs
  tf2_ros
  tf2_geometry_msgs
  tf2_eigen
  control_msgs
  moveit_ros_planning_interface
  moveit_core
  moveit_msgs
)
rclcpp_components_register_node(moveit_arm_controller_components
  PLUGIN "sobits_teleop::MoveitArmController"
  EXECUTABLE moveit_arm_controller
)

add_library(servo_target_bridge_components SHARED src/servo_target_bridge.cpp)
ament_target_dependencies(
  servo_target_bridge_components
  rclcpp
  rclcpp_components
  std_msgs
  geometry_msgs
  trajectory_msgs
  std_srvs
  moveit_msgs
  tf2_ros
  tf2_geometry_msgs
)
rclcpp_components_register_node(servo_target_bridge_components
  PLUGIN "sobits_teleop::ServoTargetBridge"
  EXECUTABLE servo_target_bridge
)

add_library(arm_scale_calibrator_components SHARED src/arm_scale_calibrator.cpp)
ament_target_dependencies(
  arm_scale_calibrator_components
  rclcpp
  rclcpp_components
  sensor_msgs
  geometry_msgs
  tf2_ros
  tf2_geometry_msgs
)
rclcpp_components_register_node(arm_scale_calibrator_components
  PLUGIN "sobits_teleop::ArmScaleCalibrator"
  EXECUTABLE arm_scale_calibrator
)

add_library(sobits_teleop_dls_kinematics_plugin SHARED src/dls_kinematics_plugin.cpp)
ament_target_dependencies(
  sobits_teleop_dls_kinematics_plugin
  rclcpp
  moveit_core
  pluginlib
  kdl_parser
  orocos_kdl
  geometry_msgs
  moveit_msgs
)
pluginlib_export_plugin_description_file(moveit_core dls_kinematics_plugin_description.xml)

install(TARGETS
  sobits_teleop_components
  moveit_arm_controller_components
  servo_target_bridge_components
  arm_scale_calibrator_components
  sobits_teleop_dls_kinematics_plugin
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

install(TARGETS
  sobits_teleop
  moveit_arm_controller
  servo_target_bridge
  arm_scale_calibrator
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY
  config
  launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/tracking_test.py
  scripts/hand_retarget.py
  scripts/head_follow.py
  scripts/quest_record_bridge.py
  scripts/hand_retarget_core.py
  scripts/hand_retarget_dex.py
  scripts/fake_quest_hand.py
  DESTINATION lib/${PROJECT_NAME}
)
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

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_pose_metrics test/test_pose_metrics.cpp)
  target_include_directories(test_pose_metrics PRIVATE include)
  ament_target_dependencies(test_pose_metrics geometry_msgs)

  ament_add_gtest(test_arm_naming test/test_arm_naming.cpp)
  target_include_directories(test_arm_naming PRIVATE include)

  ament_add_gtest(test_reach_clamp test/test_reach_clamp.cpp)
  target_include_directories(test_reach_clamp PRIVATE include)
  ament_target_dependencies(test_reach_clamp tf2_ros)

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_robot_descriptor_params test/test_robot_descriptor_params.py)
  ament_add_pytest_test(test_shared_layout test/test_shared_layout.py)
  ament_add_pytest_test(test_hand_retarget test/test_hand_retarget.py)
  ament_add_pytest_test(test_hand_retarget_dex test/test_hand_retarget_dex.py TIMEOUT 300)

  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_node_startup.py)

  find_package(srdfdom REQUIRED)
  ament_add_gtest(test_dls_kinematics test/test_dls_kinematics.cpp)
  target_include_directories(test_dls_kinematics PRIVATE include)
  target_link_libraries(test_dls_kinematics sobits_teleop_dls_kinematics_plugin)
  ament_target_dependencies(test_dls_kinematics rclcpp moveit_core urdf srdfdom)
endif()

ament_package()
