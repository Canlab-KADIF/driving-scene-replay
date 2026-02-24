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
"""Simulator-independent view of the recorded ego vehicle."""

from typing import List

import numpy as np


class EgoVehicleState:
    """Pose and drive state of the recorded vehicle at one instant.

    The recorded pose refers to the localisation reference point of the vehicle,
    which sits behind the origin the simulator places the actor at. The
    difference is applied as a longitudinal offset along the heading; set it to
    zero when the two reference points already coincide.
    """

    __slots__ = (
        "position",
        "roll_pitch_yaw_deg",
        "velocity",
        "acceleration",
        "throttle",
        "brake",
        "gear",
    )

    def __init__(self, message, longitudinal_offset_m: float = 1.0) -> None:
        heading_rad = message.heading_utm

        self.position: List[float] = [
            message.x_utm + longitudinal_offset_m * np.cos(heading_rad),
            message.y_utm + longitudinal_offset_m * np.sin(heading_rad),
            0.0,
        ]
        # Roll and pitch are not carried by the recorded message; the simulator
        # places the actor on the road surface instead of using them.
        self.roll_pitch_yaw_deg: List[float] = [
            0.0,
            0.0,
            float(np.rad2deg(heading_rad)),
        ]
        self.velocity: List[float] = [message.v_ego, 0.0, 0.0]
        self.acceleration: float = message.a_x
        self.throttle: float = message.gas_pedal_percentage
        self.brake: float = message.brake_pedal_percentage
        self.gear = message.gear_sel

    @property
    def heading_deg(self) -> float:
        return self.roll_pitch_yaw_deg[2]

    def __repr__(self) -> str:
        return (
            f"EgoVehicleState(position=({self.position[0]:.3f}, "
            f"{self.position[1]:.3f}), heading={self.heading_deg:.2f} deg, "
            f"speed={self.velocity[0]:.2f} m/s)"
        )
