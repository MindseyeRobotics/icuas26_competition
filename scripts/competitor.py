#!/usr/bin/env python3

# To run the competitor node:
# ros2 run icuas25_competitor competitor role_name:=2
# ros2 run icuas26_competition competitor role_name:=1
# ros2 launch icuas25_competition icuas_competitor.launch.py role_name:=2
# ros2 launch icuas26_competition competitor.launch.py 
# ros2 run icuas25_competitor competitor --ros-args -p role_name:=2
# ros2 run icuas25_competitor competitor --ros-args -p role_name:=2 -p config_file:=/path/to/config.yaml
# Octomap help
# ros2 service call /octomap_full octomap_msgs/srv/GetOctomap "{}"
# For binary octomap
# export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:/usr/local/lib/
import datetime
from threading import Lock

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.time import Time
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped, Quaternion, PoseArray
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String
from crazyflie_interfaces.srv import GoTo, Arm
from builtin_interfaces.msg import Duration
from c2 import FormationController
from enum import Enum
from octomap_msgs.srv import GetOctomap
#from  octomap_msgs import binaryMsgToMap
from  octomap_msgs.msg import Octomap
import octomap
#import pyoctomap
import io
import numpy as np

class FlightPhases(Enum):
    DISARMED = 0
    ARMED = 1
    Takeoff = 2
    FlyingMission = 3
    Landing = 4
    Charging = 5

    #Relaying = 3
    #HeadoftheSpear = 4

class ChargingPhases(Enum):
    FullBattery = 1
    BatteryOk = 2
    BatteryLow = 3
    Charging = 4

class Competitor(Node):
    # Topics
    TOPIC_RGB_CAMERA = "/cf_{}/image"
    TOPIC_BATTERY_STATUS = "/cf_{}/battery_status"
    TOPIC_CMD_GOTO = "/cf_{}/go_to"
    TOPIC_CMD_ARM = "/cf_{}/arm"
    TOPIC_CMD_HOVER = "/cf_{}/cmd_hover"
    TOPIC_ARUCO_POSES = "/cf_{}/aruco_poses"
    TOPIC_POSE = "/cf_{}/pose"
    TOPIC_VELOCITY = "/cf_{}/velocity"
    TOPIC_ODOM = "/cf_{}/odom"

    # Battery and charging constants
    CHARGING_Z_HEIGHT = 0.20
    CHARGING_PERCENT_MIN = 87.0
    CHARGING_PERCENT_FULL = 89.9

    def __init__(self):
        super().__init__("competitor")
        
        self.rate = self.create_rate(20.0, self.get_clock())
        # Role name parameter
        self.declare_parameter('role_name', 1)
        self.role_name = str(self.get_parameter('role_name').get_parameter_value().integer_value)
        self.get_logger().info(f"Competitor node started with role name: {self.role_name}")

        # Formation controller
        self.formation_controller = FormationController(self.role_name, logger=self.get_logger())

        # Initialize positions and state
        self.start_x = self.start_y = self.start_z = 0.0
        self.x = self.y = self.z = 0.0
        self.orientation = Quaternion()
        self.initial_pose_received = False
        self.initial_odometry_received = False
        self.initialOdometryReceivedFailedCounter = 0
        self.aruco_poses = []
        self.tree_map = None
        self.pose_info_counter=0
        self.flight_phase = FlightPhases.DISARMED
        self.visited_locations= set()
        self.visited_locations.add( (self.x, self.y, self.z) )
        self.current_location_target = None
        if (self.x, self.y, self.z) in  self.visited_locations:
            self.get_logger().info("Starting position already visited.")
        
        # Initialize subscribers
        self.init_sensors()

        # Timers
        self.log_timer = self.create_timer(2.0, self.log_info)
        self.timer = self.create_timer(2.0, self.update_formation)

        # Service clients
        self.client_goto = self.create_client(GoTo, Competitor.TOPIC_CMD_GOTO.format(self.role_name))
        self.future_client_goto = None
        self.client_arm = self.create_client(Arm, Competitor.TOPIC_CMD_ARM.format(self.role_name))
        
        # Octomap client
        self.client_octomap = self.create_client(GetOctomap, "/octomap_binary")
        self.future_octomap = None
        self.cmd_get_octomap()
        
        self.cmd_arm()  # Arm on startup
        # self.cmd_hover()  # Hover on startup
        # Battery & flight
        self.battery_phase = ChargingPhases.BatteryOk
        self.battery_percentage = 100.0
        

    def init_sensors(self):
        # Pose subscription
        self.odometry_subscriber = self.log_subscription(
        self.create_subscription(
            Odometry,
            Competitor.TOPIC_ODOM.format(self.role_name),
            self.odometry_updated,
            qos_profile=10,
        )
    )   

       # Pose subscription
        self.pose_subscriber = self.log_subscription(
            self.create_subscription(
                PoseStamped,
                Competitor.TOPIC_POSE.format(self.role_name),
                self.pose_callback,
                qos_profile=10
            )
        )

        # Velocity subscription
        self.velocity_subscriber = self.log_subscription(
            self.create_subscription(
                PoseStamped,
                Competitor.TOPIC_VELOCITY.format(self.role_name),
                self.velocity_callback,
                qos_profile=10
            )
        )

        # Battery subscription
        self.battery_status_subscriber = self.log_subscription(
            self.create_subscription(
                BatteryState,
                Competitor.TOPIC_BATTERY_STATUS.format(self.role_name),
                self.battery_callback,
                qos_profile=10
            )
        )

        # ArUco poses subscription
        self.aruco_poses_subscriber = self.log_subscription(
            self.create_subscription(
                PoseArray,
                Competitor.TOPIC_ARUCO_POSES.format(self.role_name),
                self.aruco_poses_callback,
                qos_profile=10
            )
        )
    
    def odometry_updated(self, data: Odometry):
        """
        Callback on Odometry updates
        """
        if data.pose.pose.position.x == 0.0 and data.pose.pose.position.y == 0.0 and data.pose.pose.position.z == 0.0:
            # self.get_logger().info("Received zero odometry, ignoring.")
            return
        # Uncomment to debug
        # self.get_logger().info(f"Odometry frame: {data.pose.pose.position.x}x{data.pose.pose.position.y}y{data.pose.pose.position.z}z")
        self.x = data.pose.pose.position.x
        self.y = data.pose.pose.position.y
        self.z = data.pose.pose.position.z
        self.orientation = data.pose.pose.orientation
        if not self.initial_odometry_received:
            self.start_x = self.x
            self.start_y = self.y
            self.start_z = self.z
            self.start_orientation = data.pose.pose.orientation
            self.get_logger().info(f"Initial odometry received: {self.start_x}x{self.start_y}y{self.start_z}z")
            self.initial_odometry_received=True
        if self.current_location_target is not None:
            distance_to_target = ((self.x - self.current_location_target[0])**2 + (self.y - self.current_location_target[1])**2 + (self.z - self.current_location_target[2])**2)**0.5
            if distance_to_target < 0.5:
                self.get_logger().info(f"Reached target location: {self.current_location_target}")
                self.visited_locations.add(self.current_location_target)
                self.current_location_target = None
                # self.cmd_hover(self.z)  # Hover at current height

    def pose_callback(self, msg: PoseStamped):

        if msg.pose.position.x == 0.0 and msg.pose.position.y == 0.0 and msg.pose.position.z == 0.0:
            # self.get_logger().info("Received zero pose, ignoring.")
            return
        
        self.x = msg.pose.position.x
        self.y = msg.pose.position.y
        self.z = msg.pose.position.z
        self.orientation = msg.pose.orientation

        if self.initial_pose_received is False:
            self.start_x = self.x
            self.start_y = self.y
            self.start_z = self.z
            self.start_orientation = self.orientation
            self.initial_pose_received = True
            self.get_logger().info(
                f"Initial pose received: ({self.start_x:.2f}, {self.start_y:.2f}, {self.start_z:.2f})"
            )
        if self.pose_info_counter % 100 == 0:
            # Log current position
            self.get_logger().info(f"Current position received: ({self.x:.2f}, {self.y:.2f}, {self.z:.2f})")
        self.pose_info_counter += 1
        self.pose_info_counter = self.pose_info_counter % 1000
        if self.current_location_target is not None:
            distance_to_target = self.get_distance_target()
            if distance_to_target < 0.25:
                self.get_logger().info(f"Reached target location: {self.current_location_target}")
                self.visited_locations.add(self.current_location_target)
                self.current_location_target = None

    def get_distance_target(self):
        if self.current_location_target is None:
            return 0.0
        distance_to_target = ((self.x - self.current_location_target[0])**2 + (self.y - self.current_location_target[1])**2 + (self.z - self.current_location_target[2])**2)**0.5
        return distance_to_target

    def velocity_callback(self, msg):
        # Optional: store velocity if needed
        pass

    def aruco_poses_callback(self, msg: PoseArray):
        # Save ArUco poses
        self.aruco_poses = list(msg.poses)

    def battery_callback(self, msg: BatteryState):
        """
        Callback when receiving battery status
        """
        self.battery_percentage = msg.percentage

        if msg.power_supply_status == BatteryState().POWER_SUPPLY_STATUS_CHARGING:
            self.battery_phase = ChargingPhases.Charging
        
        if self.battery_percentage >= Competitor.CHARGING_PERCENT_FULL:
            self.battery_phase = ChargingPhases.BatteryOk
        elif self.battery_percentage < Competitor.CHARGING_PERCENT_MIN:
            self.battery_phase = ChargingPhases.BatteryLow
        

    def update_formation(self):
        """
        Adjust the drone's position based on formation control
        """
        # if self.flight_phase == FlightPhases.FlyingMission:
        #     my_pos = [self.x, self.y, self.z]
        #     new_pos = self.formation_controller.adjust_position(my_pos)
        #     if new_pos:
        #         self.get_logger().info(f"Moving to new position: {new_pos}")
        #         self.x, self.y, self.z = new_pos
        pass
    
    def log_subscription(self, subscription):
        self.get_logger().info(f"Subscribed to: {subscription.topic_name}")
        return subscription

    def cmd_arm(self):
        """
        Send an Arm command to the drone
        """
        req = Arm.Request()
        req.arm = True
        self.get_logger().info("Sending Arm command")
        self.future = self.client_arm.call_async(req)
        self.flight_phase = FlightPhases.ARMED
        self.get_logger().info("Sent Arm command")
        

    def cmd_hover(self, height:float=1.0):
        """
        Send an Hover command to the drone
        """
        
        # self.get_logger().info("Sending Goto Hover command")
        self.cmd_goto(self.x, self.y, height,0.,1)
        # self.get_logger().info("Sent Hover command")

    def cmd_get_octomap(self):
        """
        Request the octomap from the octomap server
        """
        req = GetOctomap.Request()
        
        self.get_logger().info("Requesting Octomap")
        # map = self.client_octomap.call(req)
        # self.get_logger().info("Received Octomap")
        self.future_octomap = self.client_octomap.call_async(req)
        self.future_octomap.add_done_callback(self.map_callback)
        # #uture._callbacks.append(lambda f: self.get_logger().info("Octomap service call completed"))
        #rclpy.spin_until_future_complete(self, future)
       
    
    def map_callback(self, future):
        self.get_logger().info("Received Octomap message")
        if self.future_octomap.result() is not None:
            #self.octomap = self.future_octomap.result().map
            msg =  self.future_octomap.result()
            print (msg.map.binary)
            #self.octomap = msg.result().map
            # Convert ROS message to OcTree using binaryMsgToMap
            # binary_stream = io.BytesIO(bytes(msg.map.data))
            # loaded_tree = pyoctomap.OcTree(msg.map.resolution)     
            #loaded_tree.readBinary(binary_stream)
            
            self.tree_map = octomap.OcTree.binaryMsgToMap(msg.map.resolution, 
                                              msg.map.id.encode('utf-8'), 
                                              msg.map.binary, 
                                              msg.map.data.tobytes())
            self.get_logger().info("Received Octomap")
            # for node in tree.begin_tree():
            #     if tree.isNodeOccupied(node):
            #         # Process occupied nodes
            #         coord = node.getCoordinate()
            #         self.get_logger().info(f"Occupied node at {coord[0]}, {coord[1]}, {coord[2]}")

            #return octomap_msg
        else:
            self.get_logger().error("Failed to get Octomap")
            return None
        #self.map=self.octree.readBinaryFromMsg(self.octomap)
        self.future_octomap = None
    

    def cmd_goto(self, x: float, y: float, z: float, yaw: float = 0.0, duration: int = 30, debug: bool = False):
        """
        Send a GoTo command to the drone
        """
        if self.current_location_target is not None:
            self.get_logger().info("Already moving to a target location, command ignored.")
            return
        req = GoTo.Request()
        req.goal.x = x
        req.goal.y = y
        req.goal.z = z
        req.yaw = yaw
        
        self.current_location_target = (x, y, z)
        distance = self.get_distance_target()
        if distance > 1.0:
            duration = 45 + int(distance*20)  # Adjust duration based on distance
        else:
            duration = 15 + int(distance*10)
        req.duration = Duration(sec=duration)
        if debug:
            self.get_logger().info(f"Sending GoTo: {x:.2f}, {y:.2f}, {z:.2f}")
            self.get_logger().info(f"Distance to target: {distance:.2f}m")
        self.future_client_goto = self.client_goto.call_async(req)
        self.future_client_goto.add_done_callback(self.goto_callback)
        # self.get_logger().info(f"Sent GoTo command")
    
    def cmd_takeoff(self):
        """
        Send a Takeoff command to the drone
        """
        self.get_logger().info("Sending Takeoff command")
        self.cmd_goto(self.x, self.y, self.start_z + 2.0, duration=3)
        self.flight_phase = FlightPhases.Takeoff
        self.get_logger().info("Sent Takeoff command")
        
    def main_algorithm(self):
        """
        Main algorithm for the competitor drone
        """
        while rclpy.ok():
            self.get_logger().info('Looping...')
            # Perform node operations here
            self.rate.sleep() # Sleep to maintain the desired frequency



    def cmd_land_start(self):
        """
        Send a Land command to the drone
        """
        self.get_logger().info("Sending Land command")
        self.cmd_goto(self.start_x, self.start_y, Competitor.CHARGING_Z_HEIGHT, duration=1)
        self.flight_phase = FlightPhases.Landing
        self.get_logger().info("Sent Land command")

    def goto_callback(self, future):
        self.get_logger().info("GoTo command completed")
        self.future_client_goto = None

    def log_info(self):
        """
        Periodic status & decision making
        """
        # Log status
        time_str = str(datetime.timedelta(seconds=self.get_clock().now().nanoseconds / 1e9))[:10]
        
        distance = self.get_distance_target()
        self.get_logger().info(
            f"Time: {time_str}, Phase: {self.flight_phase.name}, Battery: {self.battery_percentage:.1f}%, Distance2Target: {distance:.2f}m, Position: ({self.x:.2f}, {self.y:.2f}, {self.z:.2f})"
        )
        # Handle battery & flight decisions
        if self.initial_pose_received is False:
            self.get_logger().info("Initial odometry not received yet.")
            self.initialOdometryReceivedFailedCounter += 1
            if self.initialOdometryReceivedFailedCounter > 5:
                self.get_logger().info("Initial odometry not received after multiple attempts, resetting counter.")
                self.initialOdometryReceivedFailedCounter = 0
                self.cmd_goto(self.start_x + 10, self.start_y + 10, Competitor.CHARGING_Z_HEIGHT + 10)
            return
        
        # Handle Battery when in air
        if self.flight_phase == FlightPhases.FlyingMission:
            if self.battery_percentage < Competitor.CHARGING_PERCENT_MIN:
                self.get_logger().info("Battery is low, please go to charging station!")
                
                self.battery_phase = ChargingPhases.BatteryLow
                self.get_logger().info("Begin Charging phase")
                # Go to charging station
                self.cmd_land_start()
                return
            # Explore environment
            if self.current_location_target is not None:
                self.get_logger().info(f"Currently moving to a target location, waiting. {self.current_location_target}")
                return
            random_float = np.random.random()
            
            if random_float > 0.3:
                self.get_logger().info("Decided to stay in place this cycle.")
                self.cmd_hover(self.z)
                return
            else:
                random_location = np.random.randint(0, 3, size=(3))  # Random location within 10x10x10 cube
                random_float_between0and5 = np.random.random(3) * 1.0
                random_location = random_location + random_float_between0and5
                random_location[0] = round(random_location[0], 2)
                self.get_logger().info(f"Exploring to new location: {random_location}")
                if random_location[2]<1.0:
                    random_location[2]=1.0 # Minimum height 1.0m
                self.cmd_goto(random_location[0], 2., 2., duration=15, debug=True)
            

                # if self.z <= Competitor.CHARGING_Z_HEIGHT + 0.75:
                #     self.get_logger().info("Descending to charging height")
                #     self.cmd_goto(self.start_x, self.start_y, Competitor.CHARGING_Z_HEIGHT)
                # else:
                #     self.get_logger().info("Descending to 0.5m above charging height")
                #     distance_to_charge_station = ((self.y - self.start_y)**2 + (self.z - Competitor.CHARGING_Z_HEIGHT)**2 + (self.x - self.start_x)**2)**0.5
                #     duration: int = int(distance_to_charge_station // 0.5)
                #     self.cmd_goto(self.start_x, self.start_y, Competitor.CHARGING_Z_HEIGHT + 0.5, duration=duration)
            # elif self.flight_phase == FlightPhases.Charging and self.battery_phase == ChargingPhases.BatteryOk:
            #     self.get_logger().info("TAKEOFF! - Drone is charging, but battery is good!")
            #     self.cmd_goto(self.x, self.y, self.z + 1.5)
            #     self.flight_phase = FlightPhases.
        
        elif self.flight_phase == FlightPhases.ARMED:
            self.get_logger().info("Drone is armed, taking off!")
            self.cmd_takeoff()

        elif self.flight_phase == FlightPhases.Takeoff: # If we started taking off and reached height then start mission
            if abs(self.z - (self.start_z + 1.0)) < 0.2:
                self.get_logger().info("Reached takeoff height, starting mission!")
                self.flight_phase = FlightPhases.FlyingMission
        elif self.flight_phase == FlightPhases.Charging:
            if self.battery_phase == ChargingPhases.BatteryOk:
                self.get_logger().info("Battery charged, taking off!")
                self.cmd_takeoff()
        elif self.flight_phase == FlightPhases.Landing:
            if distance <.2:
                self.get_logger().info("Landed successfully.")
                self.flight_phase = FlightPhases.Charging
            else:
                self.cmd_land_start()
        
        # if self.flight_phase == FlightPhases.ReadyToFly:
        #     self.get_logger().info("Drone is ready to fly!")
        #     self.cmd_goto(2., 2., 1.5)
        #     self.get_logger().info("Ascending to starting height")
        #     self.flight_phase = FlightPhases.HeadoftheSpear
        #     if self.aruco_poses and self.battery_percentage >= Competitor.CHARGING_PERCENT_MIN:
        #         self.flight_phase = FlightPhases.Relaying
        #         self.get_logger().info("Begin Relaying phase")
        #         first_pose = self.aruco_poses[0]
        #         self.cmd_goto(first_pose.position.x, first_pose.position.y, first_pose.position.z)
        # elif self.flight_phase == FlightPhases.Relaying:
        #     if self.aruco_poses and self.battery_percentage >= Competitor.CHARGING_PERCENT_MIN:
        #         self.get_logger().info("Relaying to ArUco marker")
        #         first_pose = self.aruco_poses[0]
        #         self.cmd_goto(first_pose.position.x, first_pose.position.y, first_pose.position.z)
        #     else:
        #         self.get_logger().info("No ArUco markers detected or battery low, hovering in place.")
        #         self.cmd_goto(self.x, self.y, self.z)

       

        

def main(args=None):
    rclpy.init(args=args)
    node = Competitor()
    # node.main_algorithm()
    # rclpy.shutdown()

    isSingleNode = True
    if isSingleNode:
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        finally:
            node.destroy_node()
            rclpy.shutdown()
    else:
        executor = MultiThreadedExecutor()
        executor.add_node(node)
        try:
            executor.spin()
        except KeyboardInterrupt:
            pass
        finally:
            executor.shutdown()
            node.destroy_node()
            rclpy.shutdown()
    

if __name__ == "__main__":
    main()
