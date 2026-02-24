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
"""Driving simulator actors from recorded road-user states.

Every spawn, move and destroy is queued and then applied as a single batch per
tick, because sending them one at a time costs one round trip each and the
scene falls behind the recording.
"""

import random
from typing import Dict, List, Optional, Sequence

import carla

from driving_scene_replay.blueprint_catalog import BlueprintCatalog
from driving_scene_replay.coordinate_transform import CoordinateTransform
from driving_scene_replay.ego_state import EgoVehicleState
from driving_scene_replay.object_state import ObjectState


class SimulatorConnectionError(RuntimeError):
    """Raised when the simulator cannot be reached or is not usable."""


class SimulatorClient:
    """Mirrors recorded road users into a running simulator."""

    def __init__(
        self,
        logger,
        host: str,
        port: int,
        source_epsg: int = 32652,
        ego_role_names: Sequence[str] = ("hero",),
        blueprint_size_table: Optional[Dict[str, List[float]]] = None,
        excluded_vehicle_blueprints: Sequence[str] = (),
        excluded_pedestrian_blueprints: Sequence[str] = (),
        connect_timeout_s: float = 5.0,
        object_ground_probe_height_m: float = 3.0,
        ego_ground_probe_height_m: float = 1.0,
    ) -> None:
        # The logger is injected rather than imported, so this class stays
        # independent of which ROS client library the node uses.
        self._logger = logger
        self._logger.info(f"connecting to the simulator at {host}:{port}")

        self._client = carla.Client(host, port)
        self._client.set_timeout(connect_timeout_s)
        try:
            self._world = self._client.get_world()
        except RuntimeError as error:
            raise SimulatorConnectionError(
                f"could not reach the simulator at {host}:{port}: {error}"
            ) from error

        self._map = self._world.get_map()
        self._object_ground_probe_height_m = object_ground_probe_height_m
        self._ego_ground_probe_height_m = ego_ground_probe_height_m

        # Variable time step: the bridge, not the simulator, sets the pace,
        # because playback follows the recorded timestamps.
        settings = self._world.get_settings()
        settings.fixed_delta_seconds = 0.0
        self._world.apply_settings(settings)

        self._catalog = self._build_catalog(
            blueprint_size_table,
            excluded_vehicle_blueprints,
            excluded_pedestrian_blueprints,
        )
        self._transform = self._build_transform(source_epsg)
        self._ego_actor = self._find_ego_actor(ego_role_names)

        # Recorded object id -> simulator actor id
        self._actor_ids: Dict[int, int] = {}
        self._reset_batch()

    # ------------------------------------------------------------------ setup

    def _build_catalog(
        self,
        blueprint_size_table: Optional[Dict[str, List[float]]],
        excluded_vehicle_blueprints: Sequence[str],
        excluded_pedestrian_blueprints: Sequence[str],
    ) -> BlueprintCatalog:
        library = self._world.get_blueprint_library()

        vehicles = [
            blueprint
            for blueprint in library.filter("vehicle.*")
            if not any(token in blueprint.id
                       for token in excluded_vehicle_blueprints)
        ]
        pedestrians = [
            blueprint
            for blueprint in library.filter("walker.pedestrian.*")
            if not any(token in blueprint.id
                       for token in excluded_pedestrian_blueprints)
        ]

        catalog = BlueprintCatalog(vehicles, pedestrians, blueprint_size_table)
        if not catalog.has_vehicles:
            raise SimulatorConnectionError(
                "the simulator offers no vehicle blueprints"
            )
        missing = catalog.unmatched_size_entries
        if missing:
            self._logger.warn(
                f"{len(missing)} configured blueprint(s) are not offered by "
                f"this simulator and will be ignored: {', '.join(missing)}"
            )
        return catalog

    def _build_transform(self, source_epsg: int) -> CoordinateTransform:
        origin = self._map.transform_to_geolocation(
            carla.Location(x=0.0, y=0.0, z=0.0)
        )
        self._logger.info(
            f"simulator map origin: lat {origin.latitude:.9f}, "
            f"lon {origin.longitude:.9f}"
        )
        return CoordinateTransform(
            origin_latitude=origin.latitude,
            origin_longitude=origin.longitude,
            source_epsg=source_epsg,
        )

    def _find_ego_actor(self, ego_role_names: Sequence[str]):
        for actor in self._world.get_actors():
            if actor.attributes.get("role_name") in ego_role_names:
                # Physics would fight the poses being written every tick
                actor.set_simulate_physics(False)
                self._logger.info(f"found the ego actor, id {actor.id}")
                return actor

        raise SimulatorConnectionError(
            "no actor with role_name in "
            f"{list(ego_role_names)} exists in the simulator; "
            "the ego vehicle has to be spawned before the bridge starts"
        )

    # ------------------------------------------------------------- transforms

    def _ground_transform(
        self, x_map: float, y_map: float, heading_deg: float,
        probe_height_m: float
    ) -> carla.Transform:
        """Places a pose on the road surface below the given map position."""
        x, y = self._transform.to_simulator_xy(x_map, y_map)
        # The recording carries no reliable height, so the pose is dropped onto
        # the nearest lane. The probe starts above the ego to stay clear of the
        # surface when the road is not flat.
        probe_z = self._ego_actor.get_location().z + probe_height_m
        waypoint = self._map.get_waypoint(carla.Location(x, y, probe_z))
        z = waypoint.transform.location.z if waypoint is not None else probe_z

        return carla.Transform(
            carla.Location(x, y, z),
            carla.Rotation(
                roll=0.0,
                pitch=0.0,
                yaw=self._transform.to_simulator_yaw(heading_deg),
            ),
        )

    def object_transform(self, state: ObjectState) -> carla.Transform:
        return self._ground_transform(
            state.position[0],
            state.position[1],
            state.heading_deg,
            self._object_ground_probe_height_m,
        )

    def ego_transform(self, state: EgoVehicleState) -> carla.Transform:
        return self._ground_transform(
            state.position[0],
            state.position[1],
            state.heading_deg,
            self._ego_ground_probe_height_m,
        )

    # ----------------------------------------------------------------- queues

    def _reset_batch(self) -> None:
        self._spawn_commands: List = []
        self._spawn_object_ids: List[int] = []
        self._transform_commands: List = []
        self._transform_object_ids: List[int] = []
        self._destroy_commands: List = []
        self._destroy_object_ids: List[int] = []
        self._ego_commands: List = []

    @property
    def spawned_object_ids(self) -> List[int]:
        return list(self._actor_ids)

    def is_spawned(self, object_id: int) -> bool:
        return object_id in self._actor_ids

    def queue_spawn(self, state: ObjectState, is_pedestrian: bool) -> None:
        """Queues a new actor for the given recorded object."""
        transform = self.object_transform(state)

        if is_pedestrian:
            if not self._catalog.has_pedestrians:
                self._logger.warn(
                    "the simulator offers no pedestrian blueprints",
                    throttle_duration_sec=10.0,
                )
                return
            blueprint = random.choice(self._catalog.pedestrian_blueprints())
        else:
            blueprint = self._catalog.match_vehicle(
                state.size, fallback=None
            )
            if blueprint is None:
                self._logger.warn(
                    f"no vehicle blueprint matched size {state.size}",
                    throttle_duration_sec=10.0,
                )
                return
            if blueprint.has_attribute("color"):
                colors = blueprint.get_attribute("color").recommended_values
                if colors:
                    blueprint.set_attribute("color", random.choice(colors))

        self._spawn_commands.append(
            carla.command.SpawnActor(blueprint, transform).then(
                carla.command.SetSimulatePhysics(
                    carla.command.FutureActor, False
                )
            )
        )
        self._spawn_object_ids.append(state.unique_id)

    def queue_transform(self, state: ObjectState, is_pedestrian: bool) -> None:
        """Queues a pose update for an actor that already exists."""
        actor_id = self._actor_ids.get(state.unique_id)
        if actor_id is None:
            return
        transform = self.object_transform(state)

        if is_pedestrian:
            # Walkers need a speed as well, otherwise they slide without
            # playing a walking animation.
            self._transform_commands.append(
                carla.command.ApplyWalkerState(actor_id, transform, state.speed)
            )
        else:
            self._transform_commands.append(
                carla.command.ApplyTransform(actor_id, transform)
            )
        self._transform_object_ids.append(state.unique_id)

    def queue_destroy(self, object_id: int) -> None:
        actor_id = self._actor_ids.get(object_id)
        if actor_id is None:
            return
        self._destroy_commands.append(carla.command.DestroyActor(actor_id))
        self._destroy_object_ids.append(object_id)

    def queue_ego_transform(self, state: EgoVehicleState) -> None:
        self._ego_commands.append(
            carla.command.ApplyTransform(
                self._ego_actor.id, self.ego_transform(state)
            )
        )

    # ------------------------------------------------------------------ apply

    def apply(self) -> None:
        """Sends every queued command as one batch and records the results."""
        commands = (
            self._spawn_commands
            + self._transform_commands
            + self._destroy_commands
            + self._ego_commands
        )
        if not commands:
            return

        try:
            responses = self._client.apply_batch_sync(commands, False)
        except RuntimeError as error:
            self._logger.error(
                f"the simulator rejected the command batch: {error}"
            )
            self._reset_batch()
            return

        offset = 0
        for index, object_id in enumerate(self._spawn_object_ids):
            response = responses[offset + index]
            if response.has_error():
                self._logger.error(
                    f"spawning object {object_id} failed: {response.error}"
                )
                continue
            self._actor_ids[object_id] = response.actor_id
        offset += len(self._spawn_commands)

        for index, object_id in enumerate(self._transform_object_ids):
            response = responses[offset + index]
            if response.has_error():
                self._logger.error(
                    f"moving object {object_id} failed: {response.error}"
                )
        offset += len(self._transform_commands)

        for index, object_id in enumerate(self._destroy_object_ids):
            response = responses[offset + index]
            if response.has_error():
                self._logger.error(
                    f"destroying object {object_id} failed: {response.error}"
                )
                continue
            self._actor_ids.pop(object_id, None)
        offset += len(self._destroy_commands)

        for index in range(len(self._ego_commands)):
            response = responses[offset + index]
            if response.has_error():
                self._logger.error(
                    f"moving the ego actor failed: {response.error}"
                )

        self._reset_batch()

    def close(self) -> None:
        """Removes every actor this bridge spawned."""
        if not self._actor_ids:
            return
        commands = [
            carla.command.DestroyActor(actor_id)
            for actor_id in self._actor_ids.values()
        ]
        try:
            self._client.apply_batch_sync(commands, False)
        except RuntimeError as error:
            self._logger.error(f"could not clean up spawned actors: {error}")
        finally:
            self._actor_ids.clear()
