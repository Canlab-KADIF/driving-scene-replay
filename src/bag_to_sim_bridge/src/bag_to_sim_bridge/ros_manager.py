#!/usr/bin/env python3
import numpy as np
import os
import time
from cyber_perception_msgs.msg import PerceptionObstacles, PerceptionObstacle, ObstacleType
from control_msgs.msg import VehicleState

from bag_to_sim_bridge.ketisim_manager import KetisimManager
from bag_to_sim_bridge.object_info import ObjectStatus
from bag_to_sim_bridge.vehicle_state import EgoVehicleState
import logging
import copy
import rospy

class ROSManager:
    def __init__(self, args):
        # self.autonomous_driving = autonomous_driving

        # self.config = Config()
        # self.config.update_config(os.path.join(os.path.dirname(__file__), 'config.json'))
        # self.traffic_light_control = self.config['map']['traffic_light_control']
        # self.sampling_time = 1/float(self.config['common']['sampling_rate'])

        self.vehicle_state = None
        self.ego_vehicle_state = None
        self.object_info_list = []
        self.object_status_list = []
        # self.traffic_light = []

        self.prev_x = 0
        self.prev_y = 0

        self.path_list_x = []
        self.path_list_y = []

        
        self.vehicle_max_steering_data = 36.25


        # ketisim world setting
        # {"isUtm":false,"utnNum":0,
        # "utmOffset":{"x":209402.1060309566,"y":533433.0550742222,"z":39.635310188720229},
        # "projData":{"SPHEROID":"GRS80","LatitudeOfOrigin":38.0,"CentralMeridian":127.0,"ScaleFactor":1.0,
        # "FalseEasting":200000.0,"FalseNorthing":600000.0}}
        self.morai_offset = {"Pangyo":[209402.1060309566, 533433.0550742222, 39.635310188720229]}
        self.morai_crs_txt = {"Pangyo": "+proj=tmerc +lat_0=" + "38.0" + " +lon_0=" + "127.0" + " +k=1 +x_0=" + "200000 " + "+y_0=" + "600000 " + "+ellps=GRS80"}

        # self.ketisim_manger = KetisimManager(args.ketisim_host, args.ketisim_port, self.morai_offset["Pangyo"], self.morai_crs_txt["Pangyo"])
        self.ketisim_manger = KetisimManager("192.168.201.101", 2000, self.morai_offset["Pangyo"], self.morai_crs_txt["Pangyo"])
        self.object_status_list = {}



    def execute(self):
        print('start simulation')
        # self._set_protocol()
        self._set_subscriber()
        print('start main_loop')
        self._main_loop()
        rospy.spin()
    
    def _set_subscriber(self):
        rospy.Subscriber("/vehicle_state", VehicleState, self._ego_info_callback)
        rospy.Subscriber("/obstacles", PerceptionObstacles, self._object_info_callback)
        # rospy.Subscriber("/vehicle_state_morai", VehicleState, self._ego_info_callback)
        # rospy.Subscriber("/obstacles_morai", PerceptionObstacles, self._object_info_callback)

    def _main_loop(self):

        try:
            while not rospy.is_shutdown():
                start_time = time.perf_counter()
                compen_time = 0
                if self.ego_vehicle_state:

                    # control_input, _ = self.autonomous_driving.execute(
                    #     self.vehicle_state, self.object_info_list, self.traffic_light
                    # )

                    # steering_input = -np.rad2deg(control_input.steering)/self.vehicle_max_steering_data

                    # self.ctrl_cmd_sender.send_data([control_input.accel, control_input.brake, steering_input])
                    
                    self.synchronization_ketisim_tick()

                    end_time = time.perf_counter()
                    # self._print_info()
                    compen_time = float((end_time - start_time))
                    # print("total time : ", str(compen_time))
                if((1/30 - compen_time) > 0):
                    time.sleep(1/30 - compen_time)
        except KeyboardInterrupt:
            logging.info('Cancelled by user.')

        finally:
            logging.info('Cleaning spawned actor in ketisim')
            self.ketisim_manger.close()
            


    def synchronization_ketisim_tick(self):

        # ego commands
        ego_vehicle_state = copy.deepcopy(self.ego_vehicle_state)
        # ego transform
        self.ketisim_manger.transform_ketisim_ego_actor(ego_vehicle_state)

        #  object commands
        object_status_list = copy.deepcopy(self.object_status_list)
        object_id_list = [object_status.unique_id for object_status in object_status_list]
        
        for object_status in object_status_list:
            if object_status.type.type != ObstacleType.VEHICLE and object_status.type.type != ObstacleType.PEDESTRIAN:
                # print("skip obstacle : ", object_status.unique_id, " type : ", object_status.type.type)
                continue

            if object_status.unique_id in self.ketisim_manger.object_id2_ketisim_id:
                # transform
                self.ketisim_manger.transform_ketisim_actor(object_status)
                
            else:
                # spawn
                self.ketisim_manger.spawn_ketisim_actor(object_status)
                
        for object_id in self.ketisim_manger.object_id2_ketisim_id:
            if object_id not in object_id_list:
                # destroy
                self.ketisim_manger.destroy_ketisim_actor(object_id)
                
        # excute commands in ketisim
        self.ketisim_manger.excute_ketisim_commands()

    def _print_info(self, control_input=''):
        os.system('cls')
        print('--------------------status-------------------------')
        print(f'x: {self.ego_vehicle_state.position[0]:.4f}, y: {self.ego_vehicle_state.position[1]:.4f}')
        print(f'velocity: {self.ego_vehicle_state.velocity[0] :.4f} km/h')
        print(f'heading: {self.ego_vehicle_state.RPY[2]:.4f} deg')

        # print('--------------------controller-------------------------')
        # print(f'accel: {control_input.accel:.4f}')
        # print(f'brake: {control_input.brake:.4f}')
        # print(f'steering_angle: {-np.rad2deg(control_input.steering):.4f} deg')

        if self.object_status_list:
            print('--------------------object-------------------------')
            print(f'object num: {len(self.object_status_list)}')
            # for i, object_info in enumerate(self.object_status_list):
                # print(self.object_status_list[i])
                #print(
                #    f'#{i} type: {object_info.type}, x: {object_info.position.x:.4f}, '
                #    f'y: {object_info.position.y:.4f}, velocity: {object_info.velocity:.4f}'
                #)

        # if self.traffic_light:
        #     print('--------------------traffic light-------------------------')
        #     print(f'traffic index: {self.traffic_light[0]}')
        #     print(f'traffic status: {self.traffic_light[1]}')

    def _ego_info_callback(self, data):
        if data:
            # self.vehicle_state = VehicleState(data[12], data[13], np.deg2rad(data[17]), data[18]/3.6)
            # self.vehicle_currenty_steer = data[-1]
            # self.ego_vehicle_state = EgoVehicleState(data.accel, data.brake, data.position.x, data.position.y, data.position.z, data.heading)
            self.ego_vehicle_state = EgoVehicleState(data)
            # print(data.heading)
        
        else:
            self.ego_vehicle_state = None

    def _object_info_callback(self, data_list):
        if data_list:
            # self.object_info_list = [ObjectInfo(data[2], data[3], data[12], data[1]) for data in data_list] # x, y, velocity, object_type, name=""
           self.object_status_list = [ObjectStatus(data) for data in data_list.perception_obstacle]
        else:
            self.object_info_list = []
            self.object_status_list = []

    def _traffic_light_callback(self, data):
        if data:
            # traffic_control (차량 신호 Green Light(16) 변경)
            if self.traffic_light_control:
                traffic_light_status = 16
                self.traffic_light_sender.send_data([data[0], traffic_light_status])
            else:
                traffic_light_status = data[2]

            self.traffic_light = [data[0], traffic_light_status]
        else:
            self.traffic_light = []