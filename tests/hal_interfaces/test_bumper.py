import sys
import unittest
from unittest.mock import MagicMock, patch

# Mock ROS 2 modules if not available (e.g. running unit tests outside Docker/ROS)
if "rclpy" not in sys.modules:
    mock_rclpy = MagicMock()
    mock_rclpy.ok.return_value = True
    mock_rclpy_node = MagicMock()
    mock_rclpy_node.Node = type("Node", (), {"__init__": lambda self, *a, **kw: None})
    sys.modules["rclpy"] = mock_rclpy
    sys.modules["rclpy.node"] = mock_rclpy_node

if "ros_gz_interfaces" not in sys.modules:
    mock_ros_gz = MagicMock()
    mock_ros_gz_msg = MagicMock()
    sys.modules["ros_gz_interfaces"] = mock_ros_gz
    sys.modules["ros_gz_interfaces.msg"] = mock_ros_gz_msg

from hal_interfaces.general.bumper import (
    BumperData,
    BumperNode,
    contactsToBumperData,
    RIGHT_BUMPER,
    CENTER_BUMPER,
    LEFT_BUMPER,
)


# Simulate the structure of ros_gz_interfaces.msg.Contacts
class MockContacts:
    def __init__(self, contacts=None):
        self.contacts = contacts if contacts is not None else []


class TestBumperLogic(unittest.TestCase):
    def test_bumperdata_str(self):
        bd = BumperData()
        bd.state = 1
        bd.bumper = LEFT_BUMPER
        s = str(bd)
        self.assertIn("state: 1", s)
        self.assertIn(f"bumper: {LEFT_BUMPER}", s)

    def test_contacts_to_bumperdata_none(self):
        # No contacts on any bumper
        contacts = [MockContacts([]), MockContacts([]), MockContacts([])]
        bd = contactsToBumperData(contacts)
        self.assertEqual(bd.state, 0)
        self.assertEqual(bd.bumper, CENTER_BUMPER)

    def test_contacts_to_bumperdata_right(self):
        # Contact only on right bumper
        contacts = [MockContacts([object()]), MockContacts([]), MockContacts([])]
        bd = contactsToBumperData(contacts)
        self.assertEqual(bd.state, 1)
        self.assertEqual(bd.bumper, RIGHT_BUMPER)

    def test_contacts_to_bumperdata_center(self):
        # Contact only on center bumper
        contacts = [MockContacts([]), MockContacts([object()]), MockContacts([])]
        bd = contactsToBumperData(contacts)
        self.assertEqual(bd.state, 1)
        self.assertEqual(bd.bumper, CENTER_BUMPER)

    def test_contacts_to_bumperdata_left(self):
        # Contact only on left bumper
        contacts = [MockContacts([]), MockContacts([]), MockContacts([object()])]
        bd = contactsToBumperData(contacts)
        self.assertEqual(bd.state, 1)
        self.assertEqual(bd.bumper, LEFT_BUMPER)

    def test_contacts_to_bumperdata_multiple(self):
        # Contacts on multiple bumpers, should pick the first (right)
        contacts = [
            MockContacts([object()]),
            MockContacts([object()]),
            MockContacts([object()]),
        ]
        bd = contactsToBumperData(contacts)
        self.assertEqual(bd.state, 1)
        self.assertEqual(bd.bumper, RIGHT_BUMPER)


class TestBumperNode(unittest.TestCase):
    def setUp(self):
        self.topics = ["/bumper/right", "/bumper/center", "/bumper/left"]

    def _create_node(self):
        with patch("hal_interfaces.general.bumper.Node.__init__", return_value=None), \
             patch("hal_interfaces.general.bumper.Contacts", MockContacts), \
             patch.object(BumperNode, "create_subscription", create=True) as mock_sub:
            node = BumperNode(self.topics)
            return node, mock_sub

    def test_init_creates_subscriptions(self):
        node, mock_sub = self._create_node()
        self.assertEqual(mock_sub.call_count, 3)
        self.assertEqual(len(node.contact_states_), 3)

    def test_callbacks_update_contact_states(self):
        node, _ = self._create_node()
        right_msg = MockContacts([object()])
        center_msg = MockContacts([object()])
        left_msg = MockContacts([object()])

        node.right_callback(right_msg)
        node.center_callback(center_msg)
        node.left_callback(left_msg)

        self.assertIs(node.contact_states_[RIGHT_BUMPER], right_msg)
        self.assertIs(node.contact_states_[CENTER_BUMPER], center_msg)
        self.assertIs(node.contact_states_[LEFT_BUMPER], left_msg)

    def test_get_bumper_data_default(self):
        node, _ = self._create_node()
        bd = node.getBumperData()
        self.assertEqual(bd.state, 0)
        self.assertEqual(bd.bumper, CENTER_BUMPER)

    def test_get_bumper_data_after_callback(self):
        node, _ = self._create_node()
        node.left_callback(MockContacts([object()]))
        bd = node.getBumperData()
        self.assertEqual(bd.state, 1)
        self.assertEqual(bd.bumper, LEFT_BUMPER)


if __name__ == "__main__":
    unittest.main()
