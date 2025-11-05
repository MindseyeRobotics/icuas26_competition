#!/usr/bin/env python3

# To run the competitor node:
# ros2 run icuas25_competitor competitor role_name:=2
# ros2 run icuas26_competition competitor role_name:=1
# ros2 launch icuas25_competition icuas_competitor.launch.py role_name:=2
# ros2 run icuas25_competitor competitor --ros-args -p role_name:=2
# ros2 run icuas25_competitor competitor --ros-args -p role_name:=2 -p config_file:=/path/to/config.yaml
# Octomap help
# ros2 service call /octomap_full octomap_msgs/srv/GetOctomap "{}"
# For binary octomap
# export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:/usr/local/lib/
# too launch all crazy flies:
# ros2 launch icuas26_competition competitor.launch.py 
# To build the package with symlink install to update the container, use the following command:
# in the root of the workspace:
# /ros2_ws/src/icuas26_competition

# colcon build --symlink-install
# source install/setup.bash
import datetime
from threading import Lock
import octomap_msgs.msg
import octomap_msgs.msg._octomap
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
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
    # Topics
    TOPIC_RGB_CAMERA = "/cf_{}/image"
    TOPIC_BATTERY_STATUS = "/cf_{}/battery_status"
    TOPIC_CMD_GOTO = "/cf_{}/go_to"
    TOPIC_CMD_ARM = "/cf_{}/arm"
    TOPIC_ARUCO_POSES = "/cf_{}/aruco_poses"
    TOPIC_POSE = "/cf_{}/pose"
    TOPIC_VELOCITY = "/cf_{}/velocity"

    # Battery and charging constants
    CHARGING_Z_HEIGHT = 0.05
    CHARGING_PERCENT_MIN = 85.0
    CHARGING_PERCENT_FULL = 90.0

    def __init__(self):
        super().__init__("competitor")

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
        self.initial_odmetry_received = False
        self.initialOdometryReceivedFailedCounter = 0
        self.aruco_poses = []

        # Initialize subscribers
        self.init_sensors()

        # Timers
        self.log_timer = self.create_timer(1.0, self.log_info)
        self.timer = self.create_timer(1.0, self.update_formation)

        # Service clients
        self.client_goto = self.create_client(GoTo, Competitor.TOPIC_CMD_GOTO.format(self.role_name))
        self.client_arm = self.create_client(Arm, Competitor.TOPIC_CMD_ARM.format(self.role_name))
        self.client_octomap = self.create_client(GetOctomap, "/octomap_binary")
        self.future_octomap = None
        #self.octomap = None
        #self.octree:pyoctomap.OcTree = pyoctomap.OcTree(1000.0)  # Dummy initialization
        self.cmd_arm()  # Arm on startup

        # Battery & flight
        self.battery_phase = ChargingPhases.FullBattery
        self.battery_percentage = 100.0
        self.flight_phase = FlightPhases.ReadyToFly

    def init_sensors(self):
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

    def pose_callback(self, msg: PoseStamped):
        self.x = msg.pose.position.x
        self.y = msg.pose.position.y
        self.z = msg.pose.position.z
        self.orientation = msg.pose.orientation

        if not self.initial_odmetry_received:
            self.start_x = self.x
            self.start_y = self.y
            self.start_z = self.z
            self.start_orientation = self.orientation
            self.initial_odmetry_received = True
            self.get_logger().info(
                f"Initial pose received: ({self.start_x:.2f}, {self.start_y:.2f}, {self.start_z:.2f})"
            )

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
        my_pos = [self.x, self.y, self.z]
        new_pos = self.formation_controller.adjust_position(my_pos)
        if new_pos:
            self.get_logger().info(f"Moving to new position: {new_pos}")
            self.x, self.y, self.z = new_pos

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
        self.get_logger().info("Sent Arm command")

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
            
            tree = octomap.OcTree.binaryMsgToMap(msg.map.resolution, 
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

    def cmd_goto(self, x: float, y: float, z: float, yaw: float = 0.0, duration: int = 10):
        """
        Send a GoTo command to the drone
        """
        req = GoTo.Request()
        req.goal.x = x
        req.goal.y = y
        req.goal.z = z
        req.yaw = yaw
        req.duration = Duration(sec=duration)
        self.get_logger().info(f"Sending GoTo: {x:.2f}, {y:.2f}, {z:.2f}")
        self.client_goto.call_async(req)
        self.get_logger().info(f"Sent GoTo command")

    def log_info(self):
        """
        Periodic status & decision making
        """
        # Handle battery & flight decisions
        if not self.initial_odmetry_received:
            self.get_logger().info("Initial odometry not received yet.")
            self.initialOdometryReceivedFailedCounter += 1
            if self.initialOdometryReceivedFailedCounter > 5:
                self.get_logger().info("Initial odometry not received after multiple attempts, resetting counter.")
                self.initialOdometryReceivedFailedCounter = 0
                self.cmd_goto(self.start_x + 10, self.start_y + 10, Competitor.CHARGING_Z_HEIGHT + 10)
            return
        else:
            self.cmd_get_octomap()

        if self.battery_percentage < Competitor.CHARGING_PERCENT_MIN:
            self.get_logger().info("Battery is low, please go to charging station!")
            self.flight_phase = FlightPhases.Charging
            self.battery_phase = ChargingPhases.BatteryLow
            self.get_logger().info("Begin Charging phase")
            # Go to charging station
            if self.z <= Competitor.CHARGING_Z_HEIGHT + 0.75:
                self.get_logger().info("Descending to charging height")
                self.cmd_goto(self.start_x, self.start_y, Competitor.CHARGING_Z_HEIGHT)
            else:
                self.get_logger().info("Descending to 0.5m above charging height")
                distance_to_charge_station = ((self.y - self.start_y)**2 + (self.z - Competitor.CHARGING_Z_HEIGHT)**2 + (self.x - self.start_x)**2)**0.5
                duration: int = int(distance_to_charge_station // 0.5)
                self.cmd_goto(self.start_x, self.start_y, Competitor.CHARGING_Z_HEIGHT + 0.5, duration=duration)
        elif self.flight_phase == FlightPhases.Charging and self.battery_phase == ChargingPhases.BatteryOk:
            self.get_logger().info("TAKEOFF! - Drone is charging, but battery is good!")
            self.cmd_goto(self.x, self.y, self.z + 1.5)
            self.flight_phase = FlightPhases.ReadyToFly
        elif self.flight_phase == FlightPhases.ReadyToFly:
            self.get_logger().info("Drone is ready to fly!")
            self.cmd_goto(2., 2., 1.5)
            self.get_logger().info("Ascending to starting height")
            if self.aruco_poses and self.battery_percentage >= Competitor.CHARGING_PERCENT_MIN:
                self.flight_phase = FlightPhases.Relaying
                self.get_logger().info("Begin Relaying phase")
                first_pose = self.aruco_poses[0]
                self.cmd_goto(first_pose.position.x, first_pose.position.y, first_pose.position.z)

        # Update formation control
        new_target = self.formation_controller.adjust_position([self.x, self.y, self.z])
        if new_target:
            self.cmd_goto(*new_target)
        else:
            self.get_logger().info("No formation adjustment needed.")

        # Log status
        time_str = str(datetime.timedelta(seconds=self.get_clock().now().nanoseconds / 1e9))[:10]
        self.get_logger().info(
            f"Time: {time_str}, Phase: {self.flight_phase.name}, Battery: {self.battery_percentage:.1f}%"
        )

def main(args=None):
    rclpy.init(args=args)
    node = Competitor()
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
    # try:
    #     rclpy.spin(node)
    # except KeyboardInterrupt:
    #     pass
    # finally:
    #     node.destroy_node()
    #     rclpy.shutdown()

if __name__ == "__main__":
    main()
