# cmake_minimum_required(VERSION 3.0.2)
# project(hands_on_planning_project)

# find_package(catkin REQUIRED COMPONENTS
#   rospy
#   sensor_msgs
#   std_msgs
#   cv_bridge
#   geometry_msgs # for service
#   message_generation # for service
# )
# ################## for service#######################
# add_service_files( 
#   FILES
#   CheckPath.srv
# )
# ####################################################
# catkin_package()

# catkin_python_setup()

# # Install Python scripts
# catkin_install_python(PROGRAMS
#   src/explore_tree_node.py
#   DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
# )

# install(DIRECTORY
#   launch
#   DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
# )



cmake_minimum_required(VERSION 3.0.2)
project(hands_on_planning_project)

find_package(catkin REQUIRED COMPONENTS
  nav_msgs
  rospy
  std_msgs
  sensor_msgs
  cv_bridge
  geometry_msgs  # for service messages
  message_generation  # for service messages
  roscpp
  pcl_ros
  image_transport
  compressed_depth_image_transport
  message_filters
)

################## Service Generation #######################
add_service_files(
  FILES
  CheckPath.srv
)

catkin_python_setup()

add_message_files(
  FILES
  PathPoint.msg
)
###############################################################

generate_messages(
  DEPENDENCIES
  std_msgs
  geometry_msgs
)

catkin_package(
  CATKIN_DEPENDS rospy sensor_msgs std_msgs cv_bridge geometry_msgs message_runtime
)
 
include_directories(
# include
  ${catkin_INCLUDE_DIRS}
)

# Install Python scripts
catkin_install_python(PROGRAMS
  scripts/explore_tree_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY
  launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

add_executable(cloud_filter_node utils/cloud_filter_node.cpp)
target_link_libraries(cloud_filter_node ${catkin_LIBRARIES})

add_executable(conversion_pc_node utils/conversion_pc_node.cpp)
target_link_libraries(conversion_pc_node ${catkin_LIBRARIES})
