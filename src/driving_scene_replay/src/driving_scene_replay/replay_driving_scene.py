#!/usr/bin/env python3
# -*- coding: utf-8 -*-
#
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
"""Node entry point: replays a recorded driving scene into a simulator.

    rosrun driving_scene_replay replay_driving_scene.py _simulator_host:=127.0.0.1

Every setting is a ROS parameter; see config/replay.yaml for what they mean.
"""

import sys
from typing import Dict

import rospy

from driving_scene_replay.scene_replay_node import SceneReplayNode, SimulatorConnectionError

# Defaults deliberately point at a simulator on this machine. The previous
# version ignored the command line and connected to a fixed address on an
# internal network, which meant the node only worked from one place.
_DEFAULTS: Dict = {
    "simulator_host": "127.0.0.1",
    "simulator_port": 2000,
    "connect_timeout_s": 5.0,
    "update_rate_hz": 30.0,
    # EPSG of the recorded coordinates. 32652 is UTM zone 52N.
    "source_epsg": 32652,
    # Attribute value that identifies the already-spawned ego actor
    "ego_role_names": ["hero"],
    # Distance from the recorded localisation reference point to the point the
    # simulator places the actor at, along the heading, in metres
    "ego_longitudinal_offset_m": 1.0,
    # Height above the ego the road-surface probe starts at, in metres
    "object_ground_probe_height_m": 3.0,
    "ego_ground_probe_height_m": 1.0,
    # Blueprint ids whose footprint is known, as id -> [length, width, height].
    # Left empty by default because the actor set belongs to the simulator
    # deployment, not to this bridge.
    "blueprint_size_table": {},
    # Substrings of blueprint ids that must never be spawned, typically the
    # model reserved for the ego vehicle
    "excluded_vehicle_blueprints": [],
    "excluded_pedestrian_blueprints": [],
}


def load_parameters() -> Dict:
    """Reads every setting from the private namespace, with defaults."""
    return {
        name: rospy.get_param(f"~{name}", default)
        for name, default in _DEFAULTS.items()
    }


def main() -> int:
    rospy.init_node("driving_scene_replay")
    parameters = load_parameters()

    try:
        bridge = SceneReplayNode(parameters)
    except SimulatorConnectionError as error:
        rospy.logfatal("%s", error)
        return 1

    bridge.run()
    return 0


if __name__ == "__main__":
    sys.exit(main())
