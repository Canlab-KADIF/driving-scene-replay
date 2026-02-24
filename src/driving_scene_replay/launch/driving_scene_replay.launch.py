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
"""Replays a recorded driving scene into a running simulator.

Before starting this, the simulator has to be running with the map of the
recorded area loaded and an ego actor whose role_name is "hero" spawned.

    ros2 launch driving_scene_replay driving_scene_replay.launch.py \
        simulator_host:=127.0.0.1

then, in another terminal:

    ros2 bag play recording_repaired
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    package_share = get_package_share_directory("driving_scene_replay")
    default_config = os.path.join(package_share, "config", "replay.yaml")

    arguments = [
        DeclareLaunchArgument(
            "simulator_host",
            default_value="127.0.0.1",
            description="Address of the simulator host.",
        ),
        DeclareLaunchArgument("simulator_port", default_value="2000"),
        DeclareLaunchArgument("config", default_value=default_config),
        DeclareLaunchArgument(
            "vehicle_state_topic", default_value="/vehicle_state"
        ),
        DeclareLaunchArgument("obstacles_topic", default_value="/obstacles"),
    ]

    bridge = Node(
        package="driving_scene_replay",
        executable="replay_driving_scene",
        name="driving_scene_replay",
        output="screen",
        emulate_tty=True,
        parameters=[
            LaunchConfiguration("config"),
            # Listed after the file so that a launch argument wins over it.
            # A launch argument is always a string, so the port is given an
            # explicit type; otherwise it would clash with the integer the
            # parameter file declares.
            {
                "simulator_host": ParameterValue(
                    LaunchConfiguration("simulator_host"), value_type=str
                ),
                "simulator_port": ParameterValue(
                    LaunchConfiguration("simulator_port"), value_type=int
                ),
            },
        ],
        remappings=[
            ("vehicle_state", LaunchConfiguration("vehicle_state_topic")),
            ("obstacles", LaunchConfiguration("obstacles_topic")),
        ],
    )

    return LaunchDescription(arguments + [bridge])
