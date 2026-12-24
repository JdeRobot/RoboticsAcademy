import rclpy
import sys
import threading
import time

from hal_interfaces.general.camera import CameraNode
from jderobot_humanoids.g1_wrapper import G1Wrapper

freq = 90.0


# Mutes exceptions
def custom_thread_excepthook(args):
    if "spin" in args.thread.name:
        return
    sys.__excepthook__(args.exc_type, args.exc_value, args.exc_traceback)


threading.excepthook = custom_thread_excepthook


def __auto_spin() -> None:
    while rclpy.ok():
        try:
            executor.spin_once(timeout_sec=0)
        except Exception:
            pass
        time.sleep(1 / freq)


# ROS2 init
if not rclpy.ok():
    rclpy.init(args=sys.argv)

# ROS2 Topics
g1 = G1Wrapper("g1")
camera_node = CameraNode("/g1/camera/image_raw")

# Spin nodes so that subscription callbacks load topic data
executor = rclpy.executors.MultiThreadedExecutor()
executor.add_node(g1)
executor.add_node(camera_node)
executor_thread = threading.Thread(target=__auto_spin, daemon=True)
executor_thread.start()


# The robot starts with the get up policy, walking needs the walk one
def __select_walk() -> None:
    deadline = time.time() + 30.0
    while g1.get_policy() != "walk" and time.time() < deadline:
        g1.set_policy("walk")
        time.sleep(0.5)


threading.Thread(target=__select_walk, daemon=True).start()

v = 0.0
w = 0.0


# Get Image from ROS Driver Camera
def getImage():
    image = camera_node.getImage()
    while image is None:
        image = camera_node.getImage()
    return image.data


# Set the velocity
def setV(velocity):
    global v
    v = float(velocity)
    g1.set_cmd_vel(v, 0.0, w)


# Set the angular velocity
def setW(velocity):
    global w
    w = float(velocity)
    g1.set_cmd_vel(v, 0.0, w)
