from rclpy.node import Node
from ros_gz_interfaces.msg import Contacts
import rclpy
import time

if not rclpy.ok():
    rclpy.init()

### AUXILIARY FUNCTIONS ###

RIGHT_BUMPER = 0
CENTER_BUMPER = 1
LEFT_BUMPER = 2

# Gazebo only publishes while there is contact, so without
# messages for this long (s) the bumper is released
RELEASE_TIME = 0.5


class BumperData:
    def __init__(self):

        self.state = 0
        self.bumper = CENTER_BUMPER

    def __str__(self):
        s = (
            "Bumper: {\n   state: "
            + str(self.state)
            + "\n   bumper: "
            + str(self.bumper)
            + "\n}"
        )
        return s


def contactsToBumperData(contacts):

    bumper_data = BumperData()

    for i in range(len(contacts)):
        if len(contacts[i].contacts) > 0:
            bumper_data.state = 1
            bumper_data.bumper = i
            break

    return bumper_data


### HAL INTERFACE ###
class BumperNode(Node):
    def __init__(self, topics):
        super().__init__("bumper_node")

        # Hardcoded for the moment to three topics
        # as dynamic callback creation is not trivial
        self.topics = topics
        self.callbacks_ = [
            self.right_callback,
            self.center_callback,
            self.left_callback,
        ]

        # Subscribe to all the callbacks
        for i in range(len(self.topics)):
            self.create_subscription(Contacts, topics[i], self.callbacks_[i], 1)

        # Right, center, left
        self.contact_states_ = [Contacts() for _ in range(3)]
        self.contact_times_ = [0.0 for _ in range(3)]

    def right_callback(self, contact):
        self.contact_states_[0] = contact
        self.contact_times_[0] = time.monotonic()

    def center_callback(self, contact):
        self.contact_states_[1] = contact
        self.contact_times_[1] = time.monotonic()

    def left_callback(self, contact):
        self.contact_states_[2] = contact
        self.contact_times_[2] = time.monotonic()

    def getBumperData(self):
        now = time.monotonic()
        return contactsToBumperData(
            [
                state if now - stamp < RELEASE_TIME else Contacts()
                for state, stamp in zip(self.contact_states_, self.contact_times_)
            ]
        )
