"""Tests for HAL bumper interface."""

import unittest
from unittest.mock import MagicMock, patch

from hal_interfaces.general.bumper import (
    BumperData,
    BumperNode,
    CENTER_BUMPER,
    LEFT_BUMPER,
    RIGHT_BUMPER,
    contactsToBumperData,
)


class MockContacts:
    """Simulate the structure of ros_gz_interfaces.msg.Contacts."""

    def __init__(self, contacts=None):
        self.contacts = contacts if contacts is not None else []


class TestBumperLogic(unittest.TestCase):
    """Tests for BumperData and contactsToBumperData."""

    def test_bumperdata_str(self):
        bd = BumperData()
        bd.state = 1
        bd.bumper = LEFT_BUMPER
        s = str(bd)
        self.assertIn("state: 1", s)
        self.assertIn(f"bumper: {LEFT_BUMPER}", s)

    def test_contacts_to_bumperdata_none(self):
        contacts = [MockContacts([]), MockContacts([]), MockContacts([])]
        bd = contactsToBumperData(contacts)
        self.assertEqual(bd.state, 0)
        self.assertEqual(bd.bumper, CENTER_BUMPER)

    def test_contacts_to_bumperdata_right(self):
        contacts = [MockContacts([object()]), MockContacts([]), MockContacts([])]
        bd = contactsToBumperData(contacts)
        self.assertEqual(bd.state, 1)
        self.assertEqual(bd.bumper, RIGHT_BUMPER)

    def test_contacts_to_bumperdata_center(self):
        contacts = [MockContacts([]), MockContacts([object()]), MockContacts([])]
        bd = contactsToBumperData(contacts)
        self.assertEqual(bd.state, 1)
        self.assertEqual(bd.bumper, CENTER_BUMPER)

    def test_contacts_to_bumperdata_left(self):
        contacts = [MockContacts([]), MockContacts([]), MockContacts([object()])]
        bd = contactsToBumperData(contacts)
        self.assertEqual(bd.state, 1)
        self.assertEqual(bd.bumper, LEFT_BUMPER)

    def test_contacts_to_bumperdata_multiple(self):
        contacts = [
            MockContacts([object()]),
            MockContacts([object()]),
            MockContacts([object()]),
        ]
        bd = contactsToBumperData(contacts)
        self.assertEqual(bd.state, 1)
        self.assertEqual(bd.bumper, RIGHT_BUMPER)


class TestBumperNode(unittest.TestCase):
    """Tests for BumperNode callbacks and getBumperData."""

    def setUp(self):
        self.topics = ["/bumper/right", "/bumper/center", "/bumper/left"]
        with (
            patch("hal_interfaces.general.bumper.Node.__init__", return_value=None),
            patch(
                "hal_interfaces.general.bumper.Node.create_subscription",
                return_value=MagicMock(),
            ) as self.mock_sub,
        ):
            self.node = BumperNode(self.topics)

    def test_initialization_creates_three_subscriptions(self):
        self.assertEqual(self.mock_sub.call_count, 3)
        self.assertEqual(len(self.node.contact_states_), 3)
        bd = self.node.getBumperData()
        self.assertEqual(bd.state, 0)
        self.assertEqual(bd.bumper, CENTER_BUMPER)

    def test_right_center_left_callbacks(self):
        self.node.right_callback(MockContacts([object()]))
        bd = self.node.getBumperData()
        self.assertEqual(bd.state, 1)
        self.assertEqual(bd.bumper, RIGHT_BUMPER)

        self.node.right_callback(MockContacts([]))
        self.node.center_callback(MockContacts([object()]))
        bd = self.node.getBumperData()
        self.assertEqual(bd.state, 1)
        self.assertEqual(bd.bumper, CENTER_BUMPER)

        self.node.center_callback(MockContacts([]))
        self.node.left_callback(MockContacts([object()]))
        bd = self.node.getBumperData()
        self.assertEqual(bd.state, 1)
        self.assertEqual(bd.bumper, LEFT_BUMPER)


if __name__ == "__main__":
    unittest.main()
