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

    ros2 run driving_scene_replay replay_driving_scene --ros-args -p simulator_host:=127.0.0.1

Every setting is a ROS parameter; see config/replay.yaml for what they mean.
"""

import sys
from typing import List, Optional

import rclpy

from driving_scene_replay.scene_replay_node import SceneReplayNode, SimulatorConnectionError


def main(argv: Optional[List[str]] = None) -> int:
    rclpy.init(args=argv)

    try:
        bridge = SceneReplayNode()
    except SimulatorConnectionError as error:
        # The node could not be constructed, so its logger is unavailable
        rclpy.logging.get_logger("driving_scene_replay").fatal(str(error))
        rclpy.try_shutdown()
        return 1

    try:
        rclpy.spin(bridge)
    except KeyboardInterrupt:
        pass
    finally:
        bridge.shutdown()
        bridge.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
