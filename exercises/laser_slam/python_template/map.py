import math

# The map image is 590 x 590 pixels of 5 cm, the world origin is at its centre
MAP_WIDTH = 590
MAP_HEIGHT = 590
SCALE = 20.0
OFFSET_X = 295.0
OFFSET_Y = 295.0


class Map:
    def __init__(self, pose_getter):
        self.pose_getter = pose_getter

    @staticmethod
    def poseToMap(x_prime, y_prime, yaw_prime):
        x = OFFSET_X + SCALE * x_prime
        y = OFFSET_Y - SCALE * y_prime
        return x, y, yaw_prime

    @staticmethod
    def mapToPose(map_x, map_y, map_yaw):
        x = (map_x - OFFSET_X) / SCALE
        y = (OFFSET_Y - map_y) / SCALE
        return x, y, map_yaw

    def getRobotCoordinates(self):
        pose = self.pose_getter()
        x, y, yaw = self.poseToMap(pose.x, pose.y, pose.yaw)
        return y, x, yaw

    # Function to reset
    def reset(self):
        # Nothing to do, service takes care!
        pass
