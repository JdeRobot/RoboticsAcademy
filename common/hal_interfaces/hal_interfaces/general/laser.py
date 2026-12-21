"""Expose ROS 2 laser scans using the JdeRobot angle convention."""

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
import sensor_msgs.msg
from math import pi as PI
import rclpy

if not rclpy.ok():
    rclpy.init()


### AUXILIARY FUNCTIONS
class LaserData:
    def __init__(self):

        self.values = []  # meters
        self.minAngle = 0  # Angle of first value (rads)
        self.maxAngle = 0  # Angle of last value (rads)
        self.minRange = 0  # Min Range possible (meters)
        self.maxRange = 0  # Max Range possible (meters)
        self.timeStamp = 0  # seconds

    def __str__(self):
        s = (
            "LaserData: {\n   minAngle: "
            + str(self.minAngle)
            + "\n   maxAngle: "
            + str(self.maxAngle)
        )
        s = (
            s
            + "\n   minRange: "
            + str(self.minRange)
            + "\n   maxRange: "
            + str(self.maxRange)
        )
        s = (
            s
            + "\n   timeStamp: "
            + str(self.timeStamp)
            + "\n   values: "
            + str(self.values)
            + "\n}"
        )
        return s


def laserScan2LaserData(scan):
    """Convert a LaserScan to LaserData without reordering the ranges.

    Add pi/2 to both angle limits so that forward is pi/2 radians.
    Keep distances in meters and convert the header timestamp to seconds.
    """
    laser = LaserData()
    laser.values = scan.ranges
    """ 
          ROS Angle Map      JdeRobot Angle Map
                0                  PI/2
                |                   |
                |                   |
       PI/2 --------- -PI/2  PI --------- 0
                |                   |
                |                   |
    """
    laser.minAngle = scan.angle_min + PI / 2
    laser.maxAngle = scan.angle_max + PI / 2
    laser.maxRange = scan.range_max
    laser.minRange = scan.range_min
    laser.timeStamp = scan.header.stamp.sec + (scan.header.stamp.nanosec * 1e-9)
    return laser


### HAL INTERFACE ###
class LaserNode(Node):
    def __init__(self, topic, node_name="laser_node"):
        super().__init__(node_name)
        self.sub = self.create_subscription(
            sensor_msgs.msg.LaserScan,
            topic,
            self.listener_callback,
            qos_profile_sensor_data,
        )
        self.last_scan_ = sensor_msgs.msg.LaserScan()

    def listener_callback(self, scan):
        self.last_scan_ = scan

    def getLaserData(self):
        return laserScan2LaserData(self.last_scan_)
