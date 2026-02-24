# Copyright 2026 Korea Electronics Technology Institute (KETI)
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

cmake_minimum_required(VERSION 3.0.2)
project(driving_scene_replay)

# Message packages that are not publicly distributed are listed here as well;
# see README.md for what they contain.
find_package(catkin REQUIRED COMPONENTS
  rospy
  cyber_perception_msgs
  control_msgs
)

catkin_python_setup()

catkin_package(
  CATKIN_DEPENDS rospy cyber_perception_msgs control_msgs
)

catkin_install_python(PROGRAMS
  src/driving_scene_replay/replay_driving_scene.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
