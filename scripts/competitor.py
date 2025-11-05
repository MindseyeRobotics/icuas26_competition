#!/usr/bin/env python3

# To run the competitor node, use the following command:
# ros2 run icuas25_competitor competitor role_name:=2
# ros2 run icuas26_competition competitor role_name:=1

# ros2 launch icuas25_competition icuas_competitor.launch.py role_name:=2
# To run the competitor node with a specific role name, use the following command:
# ros2 run icuas25_competitor competitor --ros-args -p role_name:=2
# To run the competitor node with a specific role name and a specific config file, use the following command:
# ros2 run icuas25_competitor competitor --ros-args -p role_name:=2 -p config_file:=/path/to/config.yaml

# too launch all crazy flies:
# ros2 launch icuas26_competition competitor.launch.py 
# To build the package with symlink install to update the container, use the following command:
# in the root of the workspace:
# /ros2_ws/src/icuas26_competition

# colcon build --symlink-install
# source install/setup.bash

import yaml
from pathlib import Path
#from build.crazyflie_interfaces.ament_cmake_python.crazyflie_interfaces.crazyflie_interfaces.srv._arm import Arm
from sensor_msgs.msg import BatteryState
from nav_msgs.msg import Odometry
import datetime
import hashlib
import os

import rclpy
from geometry_msgs.msg import Quaternion, PoseArray
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image, NavSatFix, Imu, PointCloud2, BatteryState
from nav_msgs.msg import Odometry
from std_msgs.msg import Empty, String

# from crazyflie_interfaces.msg import # Position, Velocity, Takeoff, Land, Stop
from crazyflie_interfaces.srv import GoTo, Arm
from builtin_interfaces.msg import Duration

from c2 import FormationController

from enum import Enum

class FlightPhases(Enum):
    ReadyToFly = 1
    Charging = 2
    Relaying = 3
    HeadoftheSpear = 4

class ChargingPhases(Enum):
    FullBattery = 1
    BatteryOk = 2
    BatteryLow = 3
    Charging = 4
    


class Competitor(Node):
    TOPIC_RGB_CAMERA = "/cf_{}/image"
    TOPIC_ODOM = "/cf_{}/odom"
    TOPIC_BATTERY_STATUS = "/cf_{}/battery_status"
    TOPIC_CMD_GOTO = "/cf_{}/go_to"
    TOPIC_CMD_ARM = "/cf_{}/arm"

    TOPIC_ARUCO_POSES = "/cf_{}/aruco_poses"
    CHARGING_Z_HEIGHT = .05
    CHARGING_PERCENT_MIN = 85.0  # Minimum battery percentage to consider the drone as "low battery"
    CHARGING_PERCENT_FULL = 90.0  # Full battery percentage
    
    # TOPIC_IR_CAMERA = "/carla/{}/front_ir/image"
    # TOPIC_LIDAR = "/carla/{}/front_lidar"
    # TOPIC_GPS = "/carla/{}/gnss"
    # TOPIC_IMU = "/carla/{}/imu"
    # TOPIC_AUDIO = "/carla/{}/audio_file_name"
    # TOPIC_COMPETITION_START = "/dtc/simulation_start"
    # TOPIC_COMPETITION_STOP = "/dtc/simulation_stop"
    # TOPIC_COMPETITOR_READY = "/dtc/competitor_ready"
    # TOPIC_TRIAGE_REPORT = "/competitor/drone_results"

    def __init__(self):
        super().__init__("competitor")

        # Declare and get role_name before using it
        self.declare_parameter('role_name', 1)
        self.role_name = str(self.get_parameter('role_name').get_parameter_value().integer_value)
        self.get_logger().info(f"Competitor node started with role name: {self.role_name}")

         # For demonstration: add some "other drones" positions
        self.formation_controller = FormationController(self.role_name, logger=self.get_logger())
        # Dummy positions for testing
        self.formation_controller.update_other_drone_position("cf_2", [0.2, 0, 0])
        self.formation_controller.update_other_drone_position("cf_3", [5, 0, 0])
        # Initialize positions
        self.start_x = 0.0
        self.start_y = 0.0
        self.start_z = 0.0
        self.start_orientation = Quaternion()
        self.x = 0.0
        self.y = 0.0
        self.z = 0.0
        self.orientation = Quaternion()

        # Initialize subscribers and timers
        self.init_sensors()
        self.log_timer = self.create_timer(1.0, self.log_info)  # faster update for testing

        # Service clients
        self.client_goto = self.create_client(GoTo, Competitor.TOPIC_CMD_GOTO.format(self.role_name))
        self.client_arm = self.create_client(Arm, Competitor.TOPIC_CMD_ARM.format(self.role_name))
        # self.timer = self.create_timer(1.0, self.update_formation)

        # Flight and battery state
        self.battery_phase = ChargingPhases.FullBattery
        self.battery_percentage = 100.0
        self.flight_phase = FlightPhases.ReadyToFly
        self.aruco_poses = []
        self.initial_odmetry_received = False
        self.initialOdometryReceivedFailedCounter = 0
        self.cmd_arm()
        

    def _param_to_dict(self, param_ros):
        """
        Turn ROS 2 parameters from the node into a dict
        """
        tree = {}
        for item in param_ros:
            t = tree
            for part in item.split('.'):
                if part == item.split('.')[-1]:
                    t = t.setdefault(part, param_ros[item].value)
                else:
                    t = t.setdefault(part, {})
        return tree
    
    def init_sensors(self):
        self.rgb_subscriber = self.log_subscription(
            self.create_subscription(
                Image,
                Competitor.TOPIC_RGB_CAMERA.format(self.role_name),
                self.on_rgb_image,
                qos_profile=10,
            )
        )
        
        self.odometry_subscriber = self.log_subscription(
            self.create_subscription(
                Odometry,
                Competitor.TOPIC_ODOM.format(self.role_name),
                self.odometry_updated,
                qos_profile=10,
            )
        )

        self.battery_status_subscriber = self.log_subscription(
            self.create_subscription(
                BatteryState,
                Competitor.TOPIC_BATTERY_STATUS.format(self.role_name),
                self.battery_callback,
                qos_profile=10,
            )
        )

        self.aruco_poses_subscriber = self.log_subscription(
            self.create_subscription(
                PoseArray,
                Competitor.TOPIC_ARUCO_POSES.format(self.role_name),
                self.aruco_poses_callback,
                qos_profile=10,
            )
        )

    def aruco_poses_callback(self, msg: PoseArray):
        """
        Callback when receiving ArUco poses
        """
        # self.get_logger().info(f"Aruco poses: {len(msg.poses)}")
        
        # Save the ArUco poses in the dictionary
        for i, pose in enumerate(msg.poses):
            self.aruco_poses.append(pose)
            # self.get_logger().info(f"Aruco pose {i}: {pose}")
            
        # self.get_logger().info(f"Aruco frame: {msg.width}x{msg.height} ({msg.encoding})")
        # self.get_logger().info(f"Aruco frame: {msg}")

    def battery_callback(self, msg):
        '''
        Callback when receiving battery status
        :param msg: BatteryState message
        :type msg: BatteryState
        '''
        self.battery_percentage = msg.percentage

        if msg.power_supply_status == BatteryState().POWER_SUPPLY_STATUS_CHARGING:
            # self.get_logger().info("Battery is charging")
            self.battery_phase = ChargingPhases.Charging

        if self.battery_percentage>=Competitor.CHARGING_PERCENT_FULL:
            self.battery_phase = ChargingPhases.BatteryOk
            
        # elif self.battery_percentage < 100 and self.battery_percentage > 90:
        #     self.battery_phase = ChargingPhases.BatteryLow

        # self.get_logger().info(f'Battery Percentage: {msg.percentage }%')

        
            
        # elif msg.power_supply_status == BatteryState().POWER_SUPPLY_STATUS_DISCHARGING:
        #     self.get_logger().info("Battery is discharging")
        # elif msg.power_supply_status == BatteryState().POWER_SUPPLY_STATUS_FULL:
        #     self.get_logger().info("Battery is full")
        # elif msg.power_supply_status == BatteryState().POWER_SUPPLY_STATUS_NOT_CHARGING:
        #     self.get_logger().info("Battery is not charging")
        # elif msg.power_supply_status == BatteryState().POWER_SUPPLY_STATUS_UNKNOWN: 
        #     self.get_logger().info("Battery status is unknown")
        # else:
        #     self.get_logger().info("Battery status is not recognized")
    
    def odometry_updated(self, data: Odometry):
        """
        Callback on Odometry updates
        """
        # self.get_logger().info(f"Odometry frame: {data.pose.pose.position.x}x{data.pose.pose.position.y}y{data.pose.pose.position.z}z")
        self.x = data.pose.pose.position.x
        self.y = data.pose.pose.position.y
        self.z = data.pose.pose.position.z
        self.orientation = data.pose.pose.orientation
        if not self.initial_odmetry_received:
            self.start_x = self.x
            self.start_y = self.y
            self.start_z = self.z
            self.start_orientation = data.pose.pose.orientation
            self.get_logger().info(f"Initial odometry received: {self.start_x}x{self.start_y}y{self.start_z}z")
            self.initial_odmetry_received=True

    def update_formation(self):
        my_pos = [self.x, self.y, self.z]
        new_pos = self.formation_controller.adjust_position(my_pos)
        if new_pos:
            self.get_logger().info(f"Moving to new position: {new_pos}")
            self.x, self.y, self.z = new_pos

    def log_subscription(self, subscription):
        self.get_logger().info(f"Subscribed to: {subscription.topic_name}")
        return subscription

    def on_rgb_image(self, image: Image):
        """
        Callback when receiving a camera image
        """
        # self.get_logger().info(f"RGB frame: {image.width}x{image.height} ({image.encoding})")

    def cmd_arm(self):
        """
        Send an Arm command to the drone
        """
        req=Arm.Request()
        req.arm = True
        self.get_logger().info("Sending Arm command")
        self.future = self.client_arm.call_async(req)
        # rclpy.spin(self,)  # Wait for the service to be available
        # rclpy.spin_until_future_complete(self, self.future)
        self.get_logger().info("Sent Arm command")

    def cmd_goto(self, x: float, y: float, z: float, yaw: float = 0.0, duration: int = 1):
        """
        Send a GoTo command to the drone
        """
        req=GoTo.Request()
        req.goal.x = x
        req.goal.y = y
        req.goal.z = z
        req.yaw = yaw
        req.duration= Duration()
        req.duration.sec = duration
        self.get_logger().info(f"Sending GoTo command: {req.goal.x}x{req.goal.y}y{req.goal.z}z")
        # self.client.call(req)
        self.future = self.client_goto.call_async(req)
        # rclpy.spin(self,)  # Wait for the service to be available
        
        #rclpy.spin_until_future_complete(self, self.future)
        self.get_logger().info(f"Sent GoTo command: {req.goal.x}x{req.goal.y}y{req.goal.z}z")

    def log_info(self):
        """
        Update the displayed info text
        """
        
        new_target = self.formation_controller.adjust_position([self.x, self.y, self.z])
        if new_target:
            self.cmd_goto(*new_target)
        time = str(datetime.timedelta(seconds=self.get_clock().now().nanoseconds / float(10**9)))[:10]

        self._info_text = [
            "Simulation time: % 12s" % time,
            "Flight phase: %s" % self.flight_phase.name,
            "Battery phase: %s" % self.battery_phase.name,
            "Battery percentage: % 3.1f%%" % self.battery_percentage,
            "Start position: % 24s" % ("(% 2.3f, % 2.3f, % 2.3f)" % (self.start_x, self.start_y, self.start_z)),
            "Current position: % 24s" % ("(% 2.3f, % 2.3f, % 2.3f)" % (self.x, self.y, self.z)),
            # "XYZ:% 24s" % ("(% 2.3f, % 2.3f, % 2.3f)" % (self.x, self.y, self.z)),
            # "Orientation: %s" % self.orientation,
        ]
        self.get_logger().info("DATA:\n%s" % "\n".join(self._info_text))
        # Decision making based on battery status and flight phase
        if not self.initial_odmetry_received:
            self.get_logger().info("Initial odometry not received yet.")
            self.initialOdometryReceivedFailedCounter+=1
            if self.initialOdometryReceivedFailedCounter>5:
                self.get_logger().info("Initial odometry not received after multiple attempts, resetting counter.")
                self.initialOdometryReceivedFailedCounter=0
                self.cmd_goto(self.start_x+10, self.start_y+10, Competitor.CHARGING_Z_HEIGHT+10)
            return

        if True or self.initial_odmetry_received: # and self.battery_phase != ChargingPhases.Charging:

            if self.battery_percentage < Competitor.CHARGING_PERCENT_MIN:
                self.get_logger().info("Battery is low, please got to charging station!")
                self.flight_phase = FlightPhases.Charging
                self.battery_phase = ChargingPhases.BatteryLow
                self.get_logger().info("Begin Charging phase")
                # Go to charging station
                if self.z<= Competitor.CHARGING_Z_HEIGHT+ 0.75:
                    # If the drone is below the charging height plus 0.75, go up to the charging height
                    self.get_logger().info("Descending to charging height")
                    self.cmd_goto(self.start_x, self.start_y, Competitor.CHARGING_Z_HEIGHT)
                else:
                    self.get_logger().info("Descending to 0.5m above charging height")
                    distance_to_charge_station = ((self.y-self.start_y)**2+(self.z - Competitor.CHARGING_Z_HEIGHT)**2 + (self.x - self.start_x)**2)**0.5
                    duration:int = int(distance_to_charge_station//0.5)
                    self.cmd_goto(self.start_x, self.start_y, Competitor.CHARGING_Z_HEIGHT+0.5, duration=duration)  # Assuming a speed of 0.5 m/s
            elif self.flight_phase == FlightPhases.Charging and self.battery_phase == ChargingPhases.BatteryOk:
                self.get_logger().info("TAKEOFF! - Drone is charging, but battery is good!")
                self.cmd_goto(self.x, self.y, self.z + 0.15)
                self.flight_phase = FlightPhases.ReadyToFly
            elif FlightPhases.ReadyToFly:
                self.get_logger().info("Drone is ready to fly!")
                # Check if the drone is ready to relay
                if self.aruco_poses and self.battery_percentage >= Competitor.CHARGING_PERCENT_MIN:
                    self.flight_phase = FlightPhases.Relaying
                    self.get_logger().info("Begin Relaying phase")
                    # Go to the first ArUco pose
                    first_pose = self.aruco_poses[0]
                    self.cmd_goto(first_pose.position.x, first_pose.position.y, first_pose.position.z)
                
                
            
            
    # def start_report_timer(self):
    #     # Creates a timer to periodically generate dummy reports
    #     timer_period = 10  # seconds
    #     self.report_timer = self.create_timer(
    #         timer_period, lambda: self.report_generator.publish_random(self.publisher_)
    #     )


def main(args=None):
    rclpy.init(args=args)
    node = Competitor()

    try:
        rclpy.spin(node)
    except SystemExit:
        print("main(): SystemExit caught in the [competitor-node]")
    except KeyboardInterrupt:
        print("main(): KeyboardInterrupt caught in the [competitor-node]")
    finally:
        print("main(): Awaiting shutdown for the [competitor-node]")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()