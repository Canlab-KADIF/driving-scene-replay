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
"""Mapping recorded UTM coordinates onto the simulator world.

The recording is in a projected CRS (UTM by default). The simulator works in a
local metric frame whose origin is a geographic point the loaded map declares,
and whose y axis points the opposite way because it is left-handed.

The projection parameters are derived from the connected simulator itself
rather than written down, so the bridge does not have to be reconfigured when a
different map is loaded.
"""

from typing import Tuple

from pyproj import CRS, Transformer

# Ellipsoid of the Korean national grid the recordings are referenced to.
_DEFAULT_ELLIPSOID = "GRS80"


class CoordinateTransform:
    """Converts recorded map coordinates into simulator world coordinates."""

    def __init__(
        self,
        origin_latitude: float,
        origin_longitude: float,
        source_epsg: int,
        ellipsoid: str = _DEFAULT_ELLIPSOID,
    ) -> None:
        """
        Args:
            origin_latitude: latitude the simulator map places at its origin.
            origin_longitude: longitude the simulator map places at its origin.
            source_epsg: EPSG code the recorded coordinates are in, for example
                32652 for UTM zone 52N.
            ellipsoid: reference ellipsoid of the simulator projection.
        """
        simulator_crs = CRS.from_proj4(
            f"+proj=tmerc +lat_0={origin_latitude} +lon_0={origin_longitude} "
            f"+k=1 +x_0=0 +y_0=0 +ellps={ellipsoid}"
        )
        self._transformer = Transformer.from_crs(
            CRS.from_epsg(source_epsg), simulator_crs
        )

    def to_simulator_xy(self, x: float, y: float) -> Tuple[float, float]:
        """Projects a recorded position into the simulator ground plane."""
        simulator_x, simulator_y = self._transformer.transform(x, y)
        # The simulator frame is left-handed, so northing is mirrored
        return simulator_x, -simulator_y

    @staticmethod
    def to_simulator_yaw(heading_deg: float) -> float:
        """Mirrors a heading to match the left-handed simulator frame."""
        return -heading_deg
