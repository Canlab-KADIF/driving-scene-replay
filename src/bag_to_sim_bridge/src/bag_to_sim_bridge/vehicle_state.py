#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# from .localization.point import Point
import numpy as np

class EgoVehicleState:
    def __init__(self, data):

        self.ctrl_mode = 0
        self.gear = data.gear_sel
        self.signed_vel = 0.0
        self.map_id = 0.0
        self.accel = data.gas_pedal_percentage
        self.brake = data.brake_pedal_percentage
        self.size = [0.0, 0.0, 0.0]
        self.overhang = 0.0
        self.wheelbase = 0.0
        self.rear_overhang = 0.0
        self.position = [data.x_utm + np.cos(data.heading_utm), data.y_utm + np.sin(data.heading_utm), 0.0]
        self.RPY = [0.0, 0.0, np.rad2deg(data.heading_utm)] #roll, pitch, yaw
        self.velocity = [data.v_ego, 0.0, 0.0]
        self.accleration = data.a_x
        self.steer = 0.0

        # vehicle pose:INSPVA
        # latitude: 37.4039876144
        # longitude: 127.108617788
        # height: 80.398000041
        # north_velocity: -1.24706877237
        # east_velocity: -4.84151372817
        # up_velocity: 0.043004976347
        # roll: 0.560085856521
        # pitch: 0.686417977625
        # azimuth: 254.624086826
        
        # inspva_msg.north_velocity = -linear_vel.y
        # inspva_msg.east_velocity = linear_vel.x
        # inspva_msg.up_velocity = linear_vel.z

        # _x, _y = self.transform_from_epsg4326_to_ketisim_ros.transform(inspva_msg.latitude, inspva_msg.longitude)
        # ego_location = Location(x=_x,y=-_y,z=inspva_msg.height)

        # _pitch = inspva_msg.pitch
        # _roll = inspva_msg.roll
        # _yaw = inspva_msg.azimuth -90.0

        # ego_rotation = Rotation(pitch=_pitch,yaw=_yaw, roll=_roll)

        # # ego_velocity = Vector3D(x=inspva_msg.north_velocity, y=-inspva_msg.east_velocity, z=inspva_msg.up_velocity)
        # ego_velocity = Vector3D(x=0.0, y=0.0, z=0.0)

        # front_ego_location = Location(x=0, y=0, z=0)
        # front_ego_location.x = ego_location.x + math.cos(math.radians(ego_rotation.yaw)) * 2.7
        # front_ego_location.y = ego_location.y + math.sin(math.radians(ego_rotation.yaw)) * 2.7
        # front_ego_location.z = ego_location.z

        # tmp_ego_rotation = Rotation()
        # tmp_ego_rotation.roll = ego_rotation.roll
        # tmp_ego_rotation.pitch = ego_rotation.pitch #self._ego_rotation.pitch
        # tmp_ego_rotation.yaw = ego_rotation.yaw
        
        # tmp_ego_location = Location()
        # tmp_ego_location.x = ego_location.x
        # tmp_ego_location.y = ego_location.y
        # tmp_ego_location.z = ego_location.z #self._road_height

        # tmp_front_ego_location = Location()
        # tmp_front_ego_location.x = front_ego_location.x
        # tmp_front_ego_location.y = front_ego_location.y
        # tmp_front_ego_location.z = front_ego_location.z #self._road_height

        # geo_ego_location = self.carla_actor.get_world().get_map().get_waypoint(tmp_ego_location)
        # geo_ego_front_location = self.carla_actor.get_world().get_map().get_waypoint(front_ego_location)

        # tmp_ego_location.z = geo_ego_location.transform.location.z
        # ground_point = None # self.carla_actor.get_world().ground_projection(tmp_ego_location, 2.0)
        # if ground_point != None:
        #     if ground_point.label == carla.libcarla.CityObjectLabel.Roads:
        #         tmp_ego_location.z = ground_point.location.z

        # front_ground_point = None # self.carla_actor.get_world().ground_projection(tmp_ego_location, 2.0)
        # if front_ground_point != None:
        #     if front_ground_point.label == carla.libcarla.CityObjectLabel.Roads:
        #         tmp_front_ego_location.z = front_ground_point.location.z

        # if ground_point != None and front_ground_point != None and ground_point.label == carla.libcarla.CityObjectLabel.Roads and front_ground_point.label == carla.libcarla.CityObjectLabel.Roads:
        #     # print('z_diff = front_ground_point.location.z - ground_point.location.z')
        #     z_diff = front_ground_point.location.z - ground_point.location.z
        # else:
        #     z_diff = geo_ego_front_location.transform.location.z - geo_ego_location.transform.location.z

        # calculated_pitch = math.atan(z_diff/1)

        # # tmp_ego_rotation.pitch = calculated_pitch

        # vehicle_transform = Transform(tmp_ego_location, tmp_ego_rotation)

        # batch_commands["ego_transform_commands"].append(carla.command.ApplyTransform(self.carla_actor.id, vehicle_transform))
        # batch_commands["ego_target_velocity_commands"].append(carla.command.ApplyTargetVelocity(self.carla_actor.id, ego_velocity))

        # excute_batch_commands = []
        # excute_batch_commands.extend(batch_commands["ego_transform_commands"])
        # excute_batch_commands.extend(batch_commands["ego_target_velocity_commands"])


    def __str__(self):
        return "%s(%r)" % (self.__class__, self.__dict__)