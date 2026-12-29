from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
import sensor_msgs.msg
from math import pi as PI
import time
import rclpy

if not rclpy.ok():
    rclpy.init()

DISCOVERY_TIME = 2.0  # seconds that ROS may need to find the publishers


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
    """
    Translates from ROS LaserScan to JderobotTypes LaserData.
    @param scan: ROS LaserScan to translate
    @type scan: LaserScan
    @return a LaserData translated from scan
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
        # HAL and WebGUI can repeat the name, and ROS warns about it if rosout is enabled
        super().__init__(node_name, enable_rosout=False)
        self.sub = self.create_subscription(
            sensor_msgs.msg.LaserScan,
            topic,
            self.listener_callback,
            qos_profile_sensor_data,
        )
        self.last_scan_ = sensor_msgs.msg.LaserScan()
        self.start_time_ = time.monotonic()

    def listener_callback(self, scan):
        self.last_scan_ = scan

    def hasPublishers(self):
        """
        Whether the laser is published. Always true during the discovery time,
        as the publishers may not have been found yet.
        """
        if time.monotonic() - self.start_time_ < DISCOVERY_TIME:
            return True
        return self.count_publishers(self.sub.topic_name) > 0

    def getLaserData(self):
        return laserScan2LaserData(self.last_scan_)
