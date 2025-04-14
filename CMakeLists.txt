cmake_minimum_required(VERSION 3.0.2)
project(hands_on_planning_project)

find_package(catkin REQUIRED COMPONENTS
  rospy
  sensor_msgs
  std_msgs
  cv_bridge
)

catkin_package()

catkin_python_setup()

# Install Python scripts
catkin_install_python(PROGRAMS
  src/explore_tree_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY
  launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)