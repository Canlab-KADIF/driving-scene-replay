#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# from ..localization.point import Point
import numpy as np

class ObjectStatus:
    def __init__(self, data):
        #  object_id, object_type, pos_x, pos_y, pos_z, heading, size_x, size_y, size_z,
        #  overhang, wheelbase, rear_overhang, vel_x, vel_y, vel_z, acc_x, acc_y, acc_z

        self.unique_id = data.id
        self.type = data.type
        self.position = [data.position.x, data.position.y, data.position.z]
        self.heading = np.rad2deg(data.theta)
        self.size = [data.length, data.width, data.height]
        self.velocity = [data.velocity.x, data.velocity.y, data.velocity.z]
        self.acceleration = [data.acceleration.x, data.acceleration.y, data.acceleration.z]

    def __str__(self):
        return "unique_id: %d, position: [%f, %f, %f], heading: %f, size: [%f, %f, %f], velocity: [%f, %f, %f], acceleration: [%f, %f, %f]" % (self.unique_id, self.position[0], self.position[1], self.position[2], self.heading, self.size[0], self.size[1], self.size[2], self.velocity[0], self.velocity[1], self.velocity[2], self.acceleration[0], self.acceleration[1], self.acceleration[2])