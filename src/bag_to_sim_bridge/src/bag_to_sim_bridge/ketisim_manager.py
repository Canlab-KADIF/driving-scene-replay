#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import numpy as np
import carla
from carla import Location, LabelledPoint, TrafficLightState
import logging
import random
import time
from datetime import datetime, timedelta
from pyproj import CRS, Transformer
from cyber_perception_msgs.msg import ObstacleType

logging.getLogger().setLevel(logging.INFO)

class KetisimManager(object):
    def __init__(self, host_ip, port, morai_map_offset=[0.0, 0.0, 0.0], morai_crs_txt=""):
        
        # command apply time check text
        # self.f = open("_all_009_clan_perc_02.csv", "w")

        # world settings
        print("try to connect KETI SIM, IP :", host_ip, ", port :", port, ", waiting for response...")

        self.client = carla.Client(host_ip, port)
        self.client.set_timeout(5.0)
        self.world = self.client.get_world()

        sim_time = self.world.get_snapshot().timestamp.platform_timestamp
        python_time = time.time()
        # Unix Epoch 시작 날짜 (1970-01-01)
        epoch = datetime(1970, 1, 1)
        seconds = python_time - sim_time
        print(seconds)
        int_seconds = int(seconds)  # 초 부분 (정수)
        milliseconds = int((seconds - int_seconds) * 1000)  # 밀리초 부분
        
        # 초를 더한 새로운 날짜 계산
        self.sim_epoch = epoch + timedelta(hours=9, seconds=int_seconds, milliseconds=milliseconds)

        # 연월일 형식으로 출력
        # print("result :", self.sim_epoch.strftime("%Y-%m-%d %H:%M:%S.%f")[:-3])

        self.start_time = time.perf_counter()
        self.first_command_batch = False
        settings = self.world.get_settings()
        settings.fixed_delta_seconds = 0.0 # Set a variable time-step
        self.world.apply_settings(settings)
        print("self.world.get_settings().fixed_delta_seconds", self.world.get_settings().fixed_delta_seconds)
        print("self.world.get_settings().synchronous_mode", self.world.get_settings().synchronous_mode)

        # basic settings

        self.blueprint_library = [bp for bp in self.world.get_blueprint_library().filter("vehicle.*")
                                  if str(bp).find("ioniq") == -1 and str(bp).find("police") == -1]
        self.ped_blueprint_library = [bp for bp in self.world.get_blueprint_library().filter("walker.pedestrian.*")
                                      if str(bp).find("0014") == -1]
        self.blueprint_library_dict = {}
        for bp in self.blueprint_library:
            self.blueprint_library_dict[bp.id] = bp
            print(str(bp))
            for recommended_value in bp.get_attribute('color').recommended_values:
                print(str(recommended_value))

        

        # bbox table
        # Actor(id=295, type=vehicle.rextonsports.2018) , length : 5.107039, width : 2.169652, height : 1.854045
        # Actor(id=296, type=vehicle.samsunggqm5.2013) , length : 4.527756, width : 2.207999, height : 1.758337
        # Actor(id=297, type=vehicle.santafe.2021) , length : 4.745705, width : 2.155836, height : 1.691523
        # Actor(id=298, type=vehicle.sonata.2018) , length : 4.854049, width : 2.066876, height : 1.483503

        # update
        # Actor(id=258, type=vehicle.rextonsports.2018) , length : 5.106661, width : 2.169652, height : 1.854044
        # Actor(id=259, type=vehicle.samsunggqm5.2013) , length : 4.527503, width : 2.207999, height : 1.758219
        # Actor(id=260, type=vehicle.santafe.2021) , length : 4.745705, width : 2.155836, height : 1.691523
        # Actor(id=266, type=vehicle.sonata.2018) , length : 4.854049, width : 2.066876, height : 1.483503
        # Actor(id=261, type=vehicle.xcient_fcev.2022) , length : 9.612415, width : 3.163451, height : 3.749496
        # Actor(id=262, type=vehicle.taxi.2018) , length : 4.854049, width : 2.066876, height : 1.648617
        # Actor(id=263, type=vehicle.ambulance.2023) , length : 5.244375, width : 2.359764, height : 2.602538
        # Actor(id=264, type=vehicle.casper.2022) , length : 3.642551, width : 1.668048, height : 1.637273
        # Actor(id=265, type=vehicle.bus.2018) , length : 11.231186, width : 3.126551, height : 3.447209
        # Actor(id=267, type=vehicle.bicycle.2024) , length : 0.000000, width : 0.331645, height : 1.334503
        # Actor(id=268, type=vehicle.bicycle_02.2024) , length : 0.000000, width : 0.331645, height : 1.334503

        # self.bbox_table[blueprint id] = [length, width, height]
        self.bbox_table = {
            "vehicle.rextonsports.2018" : [5.106661, 2.169652, 1.854044],
            "vehicle.samsunggqm5.2013" : [4.527503, 2.207999, 1.758219],
            "vehicle.santafe.2021" : [4.745705, 2.155836, 1.691523],
            "vehicle.sonata.2018" : [4.854049, 2.066876, 1.483503],
            "vehicle.taxi.2018" : [4.854049, 2.066876, 1.648617],
            "vehicle.casper.2022" : [3.642551, 1.668048, 1.637273],
            "vehicle.bus.2018" : [11.231186, 3.126551, 3.447209],
            "vehicle.bicycle.2024" : [0.000000, 0.331645, 1.334503]
        }

        # connection between ketisim and adc
        self.object_id2_ketisim_id = {}

        self.batch_commands = {
            "spawn_commands" : [],
            "transform_commands" : [],
            "destory_commands" : [],
            "ego_transform_commands" : [],

            "spawn_commands_object_id" : [],
            "transform_commands_object_id" : [],
            "destory_commands_object_id" : []
        }

        # coordinates transform
        map_center_location = carla.Location(x=0, y=0, z=0)
        map_center_geolocation = self.world.get_map().transform_to_geolocation(map_center_location)
        crs_ketisim = CRS.from_proj4("+proj=tmerc +lat_0=" + str(map_center_geolocation.latitude) + " +lon_0=" + str(map_center_geolocation.longitude) + " +k=1 +x_0=0 +y_0=0 +ellps=GRS80")
        crs_epsg32652 = CRS.from_epsg(32652)

        self.transform_from_epsg32652_to_ketisim = Transformer.from_crs(crs_epsg32652, crs_ketisim)
        # find ego vehicle as named as hero
        self.ketisim_ego_id = -1
        ego_role_name_list = ["hero"]
        for ketisim_acotr in self.world.get_actors():
            print("ketisim_acotr.id : ", ketisim_acotr.id)
            print("role name : ", ketisim_acotr.attributes.get("role_name"))
            print("type id : ", ketisim_acotr.type_id)
            print("attributes : ", ketisim_acotr.attributes)

            # if ketisim_acotr.id == 57:
            #     ketisim_acotr.set_state(TrafficLightState.GreenAndGYellow)

            if ketisim_acotr.attributes.get("role_name") in ego_role_name_list:
                self.ketisim_ego_id = ketisim_acotr.id
                self.keti_ego_actor = self.world.get_actor(ketisim_acotr.id)
                self.world.get_actor(ketisim_acotr.id).set_simulate_physics(False)
                # self.world.get_actor(ketisim_acotr.id).set_enable_gravity(False)
                print("set ego simulate_physics false")                
                break

        
        # Temp bbox getter
        # batch_commands = []
        # transform = self.keti_ego_actor.get_transform()
        # for idx, bp in enumerate(self.blueprint_library):
        #     transform.location.x += 10.0
        #     batch_commands.append(carla.command.SpawnActor(bp, transform))

        # responses = self.client.apply_batch_sync(batch_commands, False)
        # for response in responses:
        #     actor = self.world.get_actor(response.actor_id)
        #     if actor is None:
        #         print("actor %d is not exist!", response.actor_id, response.error)
        #         continue
        #     length = actor.bounding_box.extent.x * 2.0
        #     width = actor.bounding_box.extent.y * 2.0
        #     height = actor.bounding_box.extent.z * 2.0
        #     print(str(actor),", length : %f, width : %f, height : %f" % (length, width, height))

    def get_blueprint(self, keti_actor):
        bp = random.choice(self.blueprint_library)
        res = ""
        cost = 10000.0
        for key in self.bbox_table:
            mse = np.square(np.subtract(self.bbox_table[key], keti_actor.size)).mean()
            # print(key, mse)
            if mse < cost:
                # print("update key & cost : ", key, mse)
                res = key
                cost = mse

        if key.find("vehicle") == -1:
            return bp

        # bp = self.world.get_blueprint_library().find(res)
        # print("res : ", key)
        bp = self.blueprint_library_dict[res]
        print(str(bp), cost)
        return bp


    def spawn_ketisim_actor(self, keti_actor):
        """
        Put the command of spawning an actor
        """
        transform = self.get_ketisim_transform(keti_actor)

        # blueprint = random.choice(self.blueprint_library)
        if keti_actor.type.type == ObstacleType.PEDESTRIAN:
            blueprint = random.choice(self.ped_blueprint_library)
            self.batch_commands["spawn_commands"].append(carla.command.SpawnActor(blueprint, transform).then(
                    carla.command.SetSimulatePhysics(carla.command.FutureActor, False)))

        elif keti_actor.type.type == ObstacleType.VEHICLE:
            # print(keti_actor.unique_id)
            blueprint = self.get_blueprint(keti_actor)
            color = random.choice(blueprint.get_attribute('color').recommended_values)
            blueprint.set_attribute('color', color)
            # blueprint = random.choice(self.blueprint_library)
            self.batch_commands["spawn_commands"].append(carla.command.SpawnActor(blueprint, transform).then(
                    carla.command.SetSimulatePhysics(carla.command.FutureActor, False)))
            # self.batch_commands["spawn_commands"].append(carla.command.SetSimulatePhysics(carla.command.FutureActor, False))
            # self.batch_commands["spawn_commands"].append(carla.command.SetEnableGravity(carla.command.FutureActor, False))
            # self.batch_commands["spawn_commands"].append(carla.command.SpawnActor(blueprint, transform))

        # self.batch_commands["spawn_commands"].append(carla.command.SpawnActor(blueprint, transform).then(
        #         carla.command.SetSimulatePhysics(carla.command.FutureActor, False)))
        # self.batch_commands["spawn_commands"].append(carla.command.SpawnActor(blueprint, transform).then(
        #         carla.command.SetEnableGravity(carla.command.FutureActor, False)))
        
        self.batch_commands["spawn_commands_object_id"].append(keti_actor.unique_id)


    def transform_ketisim_actor(self, keti_actor):

        transform = self.get_ketisim_transform(keti_actor)
        ketisim_id = self.object_id2_ketisim_id[keti_actor.unique_id]

        if keti_actor.type.type == ObstacleType.VEHICLE:
            self.batch_commands["transform_commands"].append(carla.command.ApplyTransform(ketisim_id, transform))
        
        elif keti_actor.type.type == ObstacleType.PEDESTRIAN:
            speed = np.linalg.norm(keti_actor.velocity)
            self.batch_commands["transform_commands"].append(carla.command.ApplyWalkerState(ketisim_id, transform, speed))

        self.batch_commands["transform_commands_object_id"].append(keti_actor.unique_id)

    def transform_ketisim_ego_actor(self, ego_keti_actor):
        
        if self.ketisim_ego_id == -1:
            logging.error("not found ego vehicle in ketisim")
            print("not found ego vehicle in ketisim")
            return
    
        transform = self.get_ketisim_ego_transform(ego_keti_actor)
        self.batch_commands["ego_transform_commands"].append(carla.command.ApplyTransform(self.ketisim_ego_id, transform))


    def destroy_ketisim_actor(self, keti_actor_unique_id):

        ketisim_id = self.object_id2_ketisim_id[keti_actor_unique_id]
        self.batch_commands["destory_commands"].append(carla.command.DestroyActor(ketisim_id))
        self.batch_commands["destory_commands_object_id"].append(keti_actor_unique_id)


    def excute_ketisim_commands(self):
        batch_commands = []
        batch_commands.extend(self.batch_commands["spawn_commands"])
        batch_commands.extend(self.batch_commands["transform_commands"])
        batch_commands.extend(self.batch_commands["destory_commands"])
        batch_commands.extend(self.batch_commands["ego_transform_commands"])

        lenthes = [len(self.batch_commands["spawn_commands"]), len(self.batch_commands["transform_commands"]), len(self.batch_commands["destory_commands"]), len(self.batch_commands["ego_transform_commands"])]

        if len(batch_commands) == 0:
            return

        responses = self.client.apply_batch_sync(batch_commands, False)

        seconds = self.world.get_snapshot().timestamp.platform_timestamp
        print(self.sim_epoch.year, self.sim_epoch.month, self.sim_epoch.day, self.sim_epoch.hour, self.sim_epoch.minute, self.sim_epoch.second, self.sim_epoch.microsecond)
        int_seconds = int(seconds)
        milliseconds = int((seconds - int_seconds) * 1000)
        new_date = self.sim_epoch + timedelta(seconds=int_seconds, milliseconds=milliseconds)
        print("receive response :", new_date.strftime("%Y-%m-%d %H:%M:%S.%f")[:-3])

        # object postprocess on spawn command
        for i in range(lenthes[0]):
            object_id = self.batch_commands["spawn_commands_object_id"][i]
            response = responses[i]
            
            if response.has_error():
                logging.error('Spawn object actor (%d) failed in ketisim. %s', object_id, response.error)
                print('Spawn object actor (%d) failed in ketisim. %s', object_id, response.error)
                continue

            self.object_id2_ketisim_id[object_id] = response.actor_id
            # self.world.get_actor(response.actor_id).set_enable_gravity(False)


        # object postprocess on transform command
        for i in range(lenthes[1]):
            object_id = self.batch_commands["transform_commands_object_id"][i]
            response = responses[lenthes[0] + i]

            if response.has_error():
                logging.error('Transform object actor (%d) failed in ketisim. %s', object_id, response.error)
                print('Transform object actor (%d) failed in ketisim. %s', object_id, response.error)
                continue

        # object postprocess on destroy command
        for i in range(lenthes[2]):
            object_id = self.batch_commands["destory_commands_object_id"][i]
            response = responses[lenthes[0] + lenthes[1] + i]

            if response.has_error():
                logging.error('Destroy object actor (%d) failed in ketisim. %s', object_id, response.error)
                print('Destroy object actor (%d) failed in ketisim. %s', object_id, response.error)
                continue

            del self.object_id2_ketisim_id[object_id]

        # ego postprocess on transform command
        for i in range(lenthes[3]):
            response = responses[lenthes[0] + lenthes[1] + lenthes[2] + i]
            print(response.error)
            if response.has_error():
                logging.error('Transform *ego* object actor failed in ketisim. %s', response.error)
                print('Transform *ego* object actor failed in ketisim. %s', response.error)
                continue

        # refresh self.batch_commands
        for key in self.batch_commands:
            self.batch_commands[key] = []

    def _get_actor(self, actor_id):
        """
        Accessor for carla actor.
        """
        return self.world.get_actor(actor_id)
    
    def get_ketisim_transform(self, object):
        _xyz = object.position
        heading = -object.heading

        _x, _y = self.transform_from_epsg32652_to_ketisim.transform(_xyz[0], _xyz[1])
        _y = - _y
        # _z = _xyz[2]
        # _z = self.keti_ego_actor.get_location().z + _xyz[2]
        _z = self.keti_ego_actor.get_location().z + 3.0
        _z = self.world.get_map().get_waypoint(carla.Location(_x, _y, _z)).transform.location.z

        return carla.Transform(carla.Location(_x, _y, _z), carla.Rotation(roll=0.0,pitch=0.0,yaw=heading))

        if object.type.type == ObstacleType.PEDESTRIAN:
            return carla.Transform(carla.Location(_x, _y, _z), carla.Rotation(roll=0.0,pitch=0.0,yaw=heading))

        dist = 1.0
        front_location = carla.Location(x=0, y=0, z=0)
        front_location.x = _x + math.cos(math.radians(heading)) * dist
        front_location.y = _y + math.sin(math.radians(heading)) * dist
        front_location.z = _z
        front_location.z = self.world.get_map().get_waypoint(front_location).transform.location.z
        
        z_diff = front_location.z - _z

        calculated_pitch = np.rad2deg(math.atan(z_diff/dist))

        # TODO
        # get height of vehicle
        #geo_ego_location = self.world.get_map().get_waypoint(carla.Location(_x , _y, _z))
        #_z = geo_ego_location.transform.location.z        

        return carla.Transform(carla.Location(_x, _y, _z), carla.Rotation(roll=0.0,pitch=calculated_pitch,yaw=heading))
    
    def get_ketisim_ego_transform(self, ego_object):
        _xyz = ego_object.position
        heading = -ego_object.RPY[2]

        _x, _y = self.transform_from_epsg32652_to_ketisim.transform(_xyz[0], _xyz[1])
        _y = - _y
        # _z = _xyz[2]
        # _z = self.keti_ego_actor.get_location().z + _xyz[2]
        _z = self.keti_ego_actor.get_location().z + 1.0
        _z = self.world.get_map().get_waypoint(carla.Location(_x, _y, _z)).transform.location.z

        # print("keti actor positoin : ", ego_object.position[0], ego_object.position[1], ego_object.position[2])
        # print("sim actor positoin : ", _x, _y, _z)

        return carla.Transform(carla.Location(_x, _y, _z), carla.Rotation(roll=0.0,pitch=0.0,yaw=heading))

        dist = 1.0
        front_location = carla.Location(x=0, y=0, z=0)
        front_location.x = _x + math.cos(math.radians(heading)) * dist
        front_location.y = _y + math.sin(math.radians(heading)) * dist
        front_location.z = _z
        front_location.z = self.world.get_map().get_waypoint(front_location).transform.location.z
        
        z_diff = front_location.z - _z

        calculated_pitch = np.rad2deg(math.atan(z_diff/dist))
        print("sim actor pose : ", calculated_pitch, heading)
        print("front_location.z: ", front_location.z, " _z : ", _z)

        # TODO
        # get height of vehicle
        #geo_ego_location = self.world.get_map().get_waypoint(carla.Location(_x , _y, _z))
        #_z = geo_ego_location.transform.location.z
        
        # TODO
        # adjust full rotation
        #============================================================#
        # proj_pt = self.world.ground_projection(carla.Location(_x, _y, _z), 3.0)
        #============================================================#
        # if proj_pt is not None:
        #     print(proj_pt.location.x, proj_pt.location.y, proj_pt.location.z)
        #     return carla.Transform(proj_pt.location, carla.Rotation(yaw=heading))  

        return carla.Transform(carla.Location(_x, _y, _z), carla.Rotation(roll=0.0,pitch=calculated_pitch,yaw=heading))


    def close(self):
        # destroy spawned actors
        batch_commands = [carla.command.DestroyActor(self.object_id2_ketisim_id[object_id]) for object_id in self.object_id2_ketisim_id]
        responses = self.client.apply_batch_sync(batch_commands, False)
        # self.f.close()