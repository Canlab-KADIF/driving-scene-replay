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
"""ROS side of the bridge: subscribe to the replayed recording, drive the sim."""

import copy
from typing import Dict, List, Optional

import rospy
from control_msgs.msg import VehicleState
from cyber_perception_msgs.msg import ObstacleType, PerceptionObstacles

from driving_scene_replay.ego_state import EgoVehicleState
from driving_scene_replay.object_state import ObjectState
from driving_scene_replay.simulator_client import (
    SimulatorClient,
    SimulatorConnectionError,
)

# Only these classes have an actor model to render. Everything else perception
# reports (unknown movable, unmovable clutter) is skipped.
_RENDERED_TYPES = (ObstacleType.VEHICLE, ObstacleType.PEDESTRIAN)


class SceneReplayNode:
    """Replays a recorded driving scene into a running simulator.

    Subscribes to the ego state and the perceived objects of a bag being played
    back, and on every tick spawns, moves or removes the matching simulator
    actors so the simulated scene follows the recording.
    """

    def __init__(self, parameters: Dict) -> None:
        self._update_rate_hz: float = parameters["update_rate_hz"]
        self._ego_longitudinal_offset_m: float = parameters[
            "ego_longitudinal_offset_m"
        ]

        self._ego_state: Optional[EgoVehicleState] = None
        self._object_states: List[ObjectState] = []

        self._simulator = SimulatorClient(
            host=parameters["simulator_host"],
            port=parameters["simulator_port"],
            source_epsg=parameters["source_epsg"],
            ego_role_names=parameters["ego_role_names"],
            blueprint_size_table=parameters["blueprint_size_table"],
            excluded_vehicle_blueprints=parameters[
                "excluded_vehicle_blueprints"
            ],
            excluded_pedestrian_blueprints=parameters[
                "excluded_pedestrian_blueprints"
            ],
            connect_timeout_s=parameters["connect_timeout_s"],
            object_ground_probe_height_m=parameters[
                "object_ground_probe_height_m"
            ],
            ego_ground_probe_height_m=parameters["ego_ground_probe_height_m"],
        )

        self._ego_subscriber = rospy.Subscriber(
            "vehicle_state", VehicleState, self._on_ego_state, queue_size=10
        )
        self._object_subscriber = rospy.Subscriber(
            "obstacles", PerceptionObstacles, self._on_objects, queue_size=10
        )

    # -------------------------------------------------------------- callbacks

    def _on_ego_state(self, message: VehicleState) -> None:
        self._ego_state = EgoVehicleState(
            message, longitudinal_offset_m=self._ego_longitudinal_offset_m
        )

    def _on_objects(self, message: PerceptionObstacles) -> None:
        self._object_states = [
            ObjectState(obstacle) for obstacle in message.perception_obstacle
        ]

    # ------------------------------------------------------------------- loop

    def run(self) -> None:
        """Drives the simulator until the node is asked to shut down."""
        rate = rospy.Rate(self._update_rate_hz)
        rospy.loginfo(
            "bridging at %.1f Hz, waiting for the first ego state",
            self._update_rate_hz,
        )
        try:
            while not rospy.is_shutdown():
                if self._ego_state is not None:
                    self._tick()
                rate.sleep()
        except rospy.ROSInterruptException:
            pass
        finally:
            rospy.loginfo("removing the actors spawned by this bridge")
            self._simulator.close()

    def _tick(self) -> None:
        """Applies one frame of the recording to the simulator."""
        # The callbacks run on another thread, so the state is copied before it
        # is walked; otherwise an object can vanish mid-iteration.
        ego_state = copy.deepcopy(self._ego_state)
        object_states = copy.deepcopy(self._object_states)

        self._simulator.queue_ego_transform(ego_state)

        live_object_ids = set()
        for state in object_states:
            if state.type.type not in _RENDERED_TYPES:
                continue
            live_object_ids.add(state.unique_id)

            is_pedestrian = state.type.type == ObstacleType.PEDESTRIAN
            if self._simulator.is_spawned(state.unique_id):
                self._simulator.queue_transform(state, is_pedestrian)
            else:
                self._simulator.queue_spawn(state, is_pedestrian)

        for object_id in self._simulator.spawned_object_ids:
            if object_id not in live_object_ids:
                self._simulator.queue_destroy(object_id)

        self._simulator.apply()


__all__ = ["SceneReplayNode", "SimulatorConnectionError"]
