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
"""Choosing a simulator actor model for a perceived bounding box.

Perception reports a box, not a vehicle model. To render the recording the
bridge has to pick the available actor whose footprint is closest to that box,
which is what this module does.

The measurement table is loaded from configuration rather than compiled in,
because the actor set belongs to the simulator deployment, not to this bridge.
"""

from typing import Dict, List, Optional, Sequence

import numpy as np


class BlueprintCatalog:
    """Matches a measured bounding box to the nearest available actor model."""

    def __init__(
        self,
        blueprints: Sequence,
        pedestrian_blueprints: Sequence,
        size_table: Optional[Dict[str, List[float]]] = None,
    ) -> None:
        """
        Args:
            blueprints: vehicle blueprints offered by the simulator.
            pedestrian_blueprints: walker blueprints offered by the simulator.
            size_table: blueprint id -> [length, width, height] in metres.
                Entries whose id is not offered by the connected simulator are
                ignored, so one configuration file can serve several
                deployments.
        """
        self._by_id = {blueprint.id: blueprint for blueprint in blueprints}
        self._pedestrian_blueprints = list(pedestrian_blueprints)

        self._size_table: Dict[str, List[float]] = {}
        for blueprint_id, size in (size_table or {}).items():
            if blueprint_id in self._by_id:
                self._size_table[blueprint_id] = list(size)

    @property
    def has_vehicles(self) -> bool:
        return bool(self._by_id)

    @property
    def has_pedestrians(self) -> bool:
        return bool(self._pedestrian_blueprints)

    @property
    def unmatched_size_entries(self) -> List[str]:
        """Configured ids that the connected simulator does not offer."""
        return sorted(set(self._size_table) - set(self._by_id))

    def match_vehicle(self, size: Sequence[float], fallback):
        """Returns the vehicle blueprint whose footprint best fits ``size``.

        Args:
            size: measured [length, width, height] in metres.
            fallback: blueprint to use when no measurement table is available.

        The score is the mean squared error over the three dimensions, which
        weighs length most heavily in practice because that is where the models
        differ most.
        """
        if not self._size_table:
            return fallback

        best_id = None
        best_error = float("inf")
        for blueprint_id, reference_size in self._size_table.items():
            error = float(np.square(np.subtract(reference_size, size)).mean())
            if error < best_error:
                best_error = error
                best_id = blueprint_id

        if best_id is None:
            return fallback
        return self._by_id[best_id]

    def pedestrian_blueprints(self) -> List:
        return self._pedestrian_blueprints
