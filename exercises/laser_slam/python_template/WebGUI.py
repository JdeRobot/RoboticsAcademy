import json
import cv2
import base64
import threading
import numpy as np
import math
import sys

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image as ROSImage
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped, PoseArray

from map import Map, MAP_WIDTH, MAP_HEIGHT
from gui_interfaces.general.measuring_threading_gui_harmonic import (
    MeasuringThreadingGUI,
)
from console_interfaces.general.console import start_console


def quat_to_yaw(qw, qx, qy, qz):
    rotate_za0 = 2.0 * (qx * qy + qw * qz)
    rotate_za1 = qw * qw + qx * qx - qy * qy - qz * qz
    if rotate_za0 != 0.0 and rotate_za1 != 0.0:
        return math.atan2(rotate_za0, rotate_za1)
    return 0.0


class Pose3d:
    def __init__(self, x=0.0, y=0.0, yaw=0.0):
        self.x = x
        self.y = y
        self.yaw = yaw


class GUIBridgeNode(Node):
    def __init__(self, gui_instance):
        super().__init__("gui_bridge_node")
        self.gui = gui_instance
        self.pose = Pose3d()

        qos_transient = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

        self.create_subscription(
            ROSImage, "/webgui/user_map", self.user_map_callback, qos_transient
        )
        self.create_subscription(
            PoseArray,
            "/webgui/user_map_points",
            self.user_map_points_callback,
            qos_transient,
        )
        self.create_subscription(
            PoseStamped,
            "/webgui/estimated_pose",
            self.estimated_pose_callback,
            qos_transient,
        )
        self.create_subscription(
            PoseArray, "/webgui/particles", self.particles_callback, qos_transient
        )
        self.create_subscription(
            Odometry, "/do150/odom", self.odom_callback, qos_profile_sensor_data
        )

    def user_map_callback(self, msg):
        try:
            data = np.frombuffer(msg.data, dtype=np.uint8)
            image = data.reshape((msg.height, msg.width))
            self.gui.setUserMap(image)
        except Exception:
            pass

    def user_map_points_callback(self, msg):
        self.gui.setUserMapPoints(
            [[pose.position.x, pose.position.y] for pose in msg.poses]
        )

    def estimated_pose_callback(self, msg):
        ori = msg.pose.orientation
        self.gui.showPosition(
            msg.pose.position.x,
            msg.pose.position.y,
            quat_to_yaw(ori.w, ori.x, ori.y, ori.z),
        )

    def particles_callback(self, msg):
        particles = []
        for pose in msg.poses:
            ori = pose.orientation
            yaw = quat_to_yaw(ori.w, ori.x, ori.y, ori.z)
            particles.append([pose.position.x, pose.position.y, yaw])
        self.gui.showParticles(particles)

    def odom_callback(self, msg):
        self.pose.x = msg.pose.pose.position.x
        self.pose.y = msg.pose.pose.position.y
        ori = msg.pose.pose.orientation
        self.pose.yaw = quat_to_yaw(ori.w, ori.x, ori.y, ori.z)


class WebGUI(MeasuringThreadingGUI):
    def __init__(self, host="ws://127.0.0.1:2303", freq=30.0):
        super().__init__(host)

        self.user_map = None
        self.image_lock = threading.Lock()
        self.payload = {
            "user_map": "",
            "real_pose": "",
            "user_pose": "",
            "particles": "",
        }

        self.particles = []
        self.user_pose = None

        self.bridge_node = None
        self.executor = None
        self.executor_thread = None

        self._setup_ros2()

        self.map = Map(self.get_pose3d)

        self.start()

    def _setup_ros2(self):
        if not rclpy.ok():
            rclpy.init(args=sys.argv)

        self.bridge_node = GUIBridgeNode(self)

        self.executor = MultiThreadedExecutor()
        self.executor.add_node(self.bridge_node)

        self.executor_thread = threading.Thread(
            target=self.executor.spin, daemon=True, name="webgui_ros2_executor"
        )
        self.executor_thread.start()

    def get_pose3d(self):
        return Pose3d(
            self.bridge_node.pose.x, self.bridge_node.pose.y, self.bridge_node.pose.yaw
        )

    async def update_gui(self):
        pos_message = self.map.getRobotCoordinates()
        self.payload["real_pose"] = str(pos_message)

        if self.user_pose is not None:
            self.payload["user_pose"] = str(self.user_pose)
        else:
            self.payload["user_pose"] = ""

        self.payload["particles"] = json.dumps(self.particles)

        with self.image_lock:
            user_map = self.user_map

        if np.any(user_map):
            _, encoded_image = cv2.imencode(".JPEG", user_map)
            b64 = base64.b64encode(encoded_image).decode("utf-8")
            shape = user_map.shape
        else:
            b64 = None
            shape = 0

        payload_img = {
            "user_map": b64,
            "shape": shape,
        }

        self.payload["user_map"] = json.dumps(payload_img)
        message = json.dumps(self.payload)
        await self.send_to_client(message)

    def setUserMap(self, image):
        if image.shape[0] != MAP_HEIGHT or image.shape[1] != MAP_WIDTH:
            raise ValueError(
                f"map passed has the wrong dimensions, it has to be {MAP_HEIGHT} pixels high and {MAP_WIDTH} pixels wide"
            )

        if len(image.shape) == 2:
            processed_image = np.stack((image,) * 3, axis=-1)
        else:
            processed_image = image

        with self.image_lock:
            self.user_map = processed_image.astype(np.uint8)

    def setUserMapPoints(self, points):
        # every point in meters becomes a black pixel of a white map
        image = np.full((MAP_HEIGHT, MAP_WIDTH), 255, np.uint8)
        points = np.asarray(points, dtype=np.float64).reshape(-1, 2)
        if len(points):
            x, y, _ = Map.poseToMap(points[:, 0], points[:, 1], 0)
            x = np.round(x).astype(int)
            y = np.round(y).astype(int)
            inside = (x >= 0) & (x < MAP_WIDTH) & (y >= 0) & (y < MAP_HEIGHT)
            image[y[inside], x[inside]] = 0
        self.setUserMap(image)

    def showPosition(self, x, y, angle):
        map_x, map_y, map_yaw = Map.poseToMap(float(x), float(y), float(angle))
        self.user_pose = (map_y, map_x, map_yaw)

    def showParticles(self, particles):
        if particles:
            self.particles = []
            for particle in particles:
                map_x, map_y, map_yaw = Map.poseToMap(
                    float(particle[0]), float(particle[1]), float(particle[2])
                )
                self.particles.append([map_x, map_y, map_yaw])
        else:
            self.particles = []

    def poseToMap(self, x_prime, y_prime, yaw_prime):
        x, y, yaw = Map.poseToMap(x_prime, y_prime, yaw_prime)
        return [round(x), round(y), yaw]

    def mapToPose(self, map_x, map_y, map_yaw):
        x, y, yaw = Map.mapToPose(map_x, map_y, map_yaw)
        return [x, y, yaw]

    def __del__(self):
        try:
            if self.executor:
                self.executor.shutdown()
        except Exception:
            pass


host = "ws://127.0.0.1:2303"
gui = WebGUI(host)

start_console()


def setUserMap(image):
    gui.setUserMap(image)


def setUserMapPoints(points):
    gui.setUserMapPoints(points)


def showPosition(x, y, angle):
    gui.showPosition(x, y, angle)


def showParticles(particles):
    gui.showParticles(particles)


def poseToMap(x_prime, y_prime, yaw_prime):
    return gui.poseToMap(x_prime, y_prime, yaw_prime)


def mapToPose(x, y, yaw):
    return gui.mapToPose(x, y, yaw)
