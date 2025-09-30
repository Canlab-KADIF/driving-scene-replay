#!/usr/bin/env python3
import rospy
import argparse

from bag_to_sim_bridge.ros_manager import ROSManager

def main(args):
    rospy.init_node('bag_to_sim_bridge', anonymous=True)
    ros_manager = ROSManager(args)
    ros_manager.execute()

if __name__ == '__main__':
    argparser = argparse.ArgumentParser(description=__doc__)
    argparser.add_argument('--ketisim-host',
                           metavar='H',
                           default='127.0.0.1',
                           help='IP of the carla host server (default: 127.0.0.1)')
    argparser.add_argument('--ketisim-port',
                           metavar='P',
                           default=2000,
                           type=int,
                           help='TCP port to listen to (default: 2000)')
    
    arguments = argparser.parse_args()

    main(arguments)
