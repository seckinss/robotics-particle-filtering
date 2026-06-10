cmake_minimum_required(VERSION 3.0.2)
project(particle_filter_localization)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  geometry_msgs
  nav_msgs
  sensor_msgs
  visualization_msgs
  gazebo_msgs
  tf2_ros
  message_generation
)

add_message_files(
  FILES
  ARDetection.msg
)

generate_messages(
  DEPENDENCIES
  std_msgs
  geometry_msgs
)

catkin_package(
  CATKIN_DEPENDS
    rospy
    std_msgs
    geometry_msgs
    nav_msgs
    sensor_msgs
    visualization_msgs
    gazebo_msgs
    tf2_ros
    message_runtime
)

install(PROGRAMS
  scripts/ar_detector.py
  scripts/particle_filter.py
  scripts/visualizer.py
  scripts/wasd_teleop.py
  scripts/aruco_camera_detector.py
  scripts/make_aruco_marker.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch worlds urdf config rviz models
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
