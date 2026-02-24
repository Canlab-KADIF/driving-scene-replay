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
"""Simulator-independent view of one perceived road user."""

from typing import List

import numpy as np


class ObjectState:
    """One surrounding object at one instant, in map (UTM) coordinates.

    Converting the perception message into this plain object at the subscriber
    keeps the simulator code free of ROS message types, so the same client can
    be driven from a different source without touching it.
    """

    __slots__ = (
        "unique_id",
        "type",
        "position",
        "heading_deg",
        "size",
        "velocity",
        "acceleration",
    )

    def __init__(self, message) -> None:
        self.unique_id: int = message.id
        # Kept as the original message field so the caller can compare it
        # against cyber_perception_msgs.ObstacleType constants
        self.type = message.type
        self.position: List[float] = [
            message.position.x,
            message.position.y,
            message.position.z,
        ]
        # Degrees, because that is what the simulator rotation expects
        self.heading_deg: float = float(np.rad2deg(message.theta))
        self.size: List[float] = [message.length, message.width, message.height]
        self.velocity: List[float] = [
            message.velocity.x,
            message.velocity.y,
            message.velocity.z,
        ]
        self.acceleration: List[float] = [
            message.acceleration.x,
            message.acceleration.y,
            message.acceleration.z,
        ]

    @property
    def speed(self) -> float:
        """Speed in m/s."""
        return float(np.linalg.norm(self.velocity))

    def __repr__(self) -> str:
        return (
            f"ObjectState(id={self.unique_id}, "
            f"position=({self.position[0]:.3f}, {self.position[1]:.3f}, "
            f"{self.position[2]:.3f}), heading={self.heading_deg:.2f} deg, "
            f"size={self.size}, speed={self.speed:.2f} m/s)"
        )
