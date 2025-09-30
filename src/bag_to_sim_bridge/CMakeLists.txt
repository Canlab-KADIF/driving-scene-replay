cmake_minimum_required(VERSION 3.0.2)
project(bag_to_sim_bridge)

## Compile as C++11, supported in ROS Kinetic and newer
# add_compile_options(-std=c++14)

catkin_python_setup()

find_package(catkin REQUIRED COMPONENTS
  rospy
#   std_msgs
#   sensor_msgs
#   geometry_msgs
#   nav_msgs
#   tf2_msgs
#   visualization_msgs
#   perception_msgs
  cyber_perception_msgs
  # morai_msgs
#   map
#   utils
)

catkin_package()

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${utils_INCLUDE_DIRS}
)

# catkin_install_python(PROGRAMS src/bag_to_sim_bridge/test2.py src/bag_to_sim_bridge/test.py src/bag_to_sim_bridge/adc_to_ketisim.py
#   DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
# )

catkin_install_python(PROGRAMS src/bag_to_sim_bridge/adc_to_ketisim.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)