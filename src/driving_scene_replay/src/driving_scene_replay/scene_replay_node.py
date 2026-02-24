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
from typing import Any, Dict, List, Optional

from control_msgs.msg import VehicleState
from cyber_perception_msgs.msg import ObstacleType, PerceptionObstacles
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)

from driving_scene_replay.ego_state import EgoVehicleState
from driving_scene_replay.object_state import ObjectState
from driving_scene_replay.simulator_client import (
    SimulatorClient,
    SimulatorConnectionError,
)

# Only these classes have an actor model to render. Everything else perception
# reports (unknown movable, unmovable clutter) is skipped.
_RENDERED_TYPES = (ObstacleType.VEHICLE, ObstacleType.PEDESTRIAN)

# Every setting, with the default that applies when the parameter is not set.
_DEFAULTS: Dict[str, Any] = {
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
    # Substrings of blueprint ids that must never be spawned, typically the
    # model reserved for the ego vehicle
    "excluded_vehicle_blueprints": [],
    "excluded_pedestrian_blueprints": [],
}

# Blueprint footprints are supplied as blueprint_sizes.<blueprint id>, because
# ROS 2 parameters are a flat namespace. The dots inside a blueprint id are
# preserved by get_parameters_by_prefix, so no escaping is needed.
_BLUEPRINT_SIZE_PREFIX = "blueprint_sizes"


def replayed_topic_qos() -> QoSProfile:
    """QoS for topics fed by `ros2 bag play`.

    The player republishes with the profile that was recorded, which for a
    high-rate perception stream is best effort. A reliable subscription would
    not match it and would silently receive nothing, so the looser policy is
    used deliberately rather than left at the rclpy default.
    """
    return QoSProfile(
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=10,
        reliability=QoSReliabilityPolicy.BEST_EFFORT,
        durability=QoSDurabilityPolicy.VOLATILE,
    )


class SceneReplayNode(Node):
    """Replays a recorded driving scene into a running simulator.

    Subscribes to the ego state and the perceived objects of a bag being played
    back, and on every tick spawns, moves or removes the matching simulator
    actors so the simulated scene follows the recording.
    """

    def __init__(self) -> None:
        # Overrides are declared automatically so that the blueprint footprint
        # table, whose entry names are not known in advance, can be read back.
        super().__init__(
            "driving_scene_replay",
            automatically_declare_parameters_from_overrides=True,
        )
        for name, default in _DEFAULTS.items():
            if not self.has_parameter(name):
                self.declare_parameter(name, default)

        self._update_rate_hz: float = self._get("update_rate_hz")
        self._ego_longitudinal_offset_m: float = self._get(
            "ego_longitudinal_offset_m"
        )

        self._ego_state: Optional[EgoVehicleState] = None
        self._object_states: List[ObjectState] = []

        self._simulator = SimulatorClient(
            logger=self.get_logger(),
            host=self._get("simulator_host"),
            port=self._get("simulator_port"),
            source_epsg=self._get("source_epsg"),
            ego_role_names=self._get("ego_role_names"),
            blueprint_size_table=self._load_blueprint_size_table(),
            excluded_vehicle_blueprints=self._get(
                "excluded_vehicle_blueprints"
            ),
            excluded_pedestrian_blueprints=self._get(
                "excluded_pedestrian_blueprints"
            ),
            connect_timeout_s=self._get("connect_timeout_s"),
            object_ground_probe_height_m=self._get(
                "object_ground_probe_height_m"
            ),
            ego_ground_probe_height_m=self._get("ego_ground_probe_height_m"),
        )

        qos = replayed_topic_qos()
        self._ego_subscription = self.create_subscription(
            VehicleState, "vehicle_state", self._on_ego_state, qos
        )
        self._object_subscription = self.create_subscription(
            PerceptionObstacles, "obstacles", self._on_objects, qos
        )

        self._timer = self.create_timer(1.0 / self._update_rate_hz, self._tick)
        self.get_logger().info(
            f"bridging at {self._update_rate_hz:.1f} Hz, "
            "waiting for the first ego state"
        )

    # ------------------------------------------------------------- parameters

    def _get(self, name: str) -> Any:
        return self.get_parameter(name).value

    def _load_blueprint_size_table(self) -> Dict[str, List[float]]:
        """Reads blueprint_sizes.* into a blueprint id -> footprint mapping."""
        table: Dict[str, List[float]] = {}
        for blueprint_id, parameter in self.get_parameters_by_prefix(
            _BLUEPRINT_SIZE_PREFIX
        ).items():
            size = parameter.value
            if not isinstance(size, (list, tuple)) or len(size) != 3:
                self.get_logger().warn(
                    f"ignoring {_BLUEPRINT_SIZE_PREFIX}.{blueprint_id}: "
                    "expected [length, width, height]"
                )
                continue
            table[blueprint_id] = [float(value) for value in size]

        if not table:
            self.get_logger().warn(
                "no blueprint footprints configured, so actor model matching "
                "is disabled; see the blueprint_sizes entries in replay.yaml"
            )
        return table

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

    def _tick(self) -> None:
        """Applies one frame of the recording to the simulator."""
        if self._ego_state is None:
            return

        # The callbacks run on the executor thread, so the state is copied
        # before it is walked; otherwise an object can vanish mid-iteration.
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

    def shutdown(self) -> None:
        """Removes the actors this bridge spawned."""
        self.get_logger().info("removing the actors spawned by this bridge")
        self._simulator.close()


__all__ = ["SceneReplayNode", "SimulatorConnectionError", "replayed_topic_qos"]
