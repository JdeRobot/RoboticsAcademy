"""Tests for MeasuringThreadingGUI (harmonic and no_sim)."""

import json
import sys
import unittest
from datetime import datetime
from unittest.mock import MagicMock, patch

try:
    import robotics_application_manager  # noqa: F401
except ImportError:
    sys.modules["robotics_application_manager"] = MagicMock()

from gui_interfaces.general.measuring_threading_gui_harmonic import (
    MeasuringThreadingGUI as HarmonicMeasuringGUI,
)
from gui_interfaces.general.measuring_threading_gui_no_sim import (
    MeasuringThreadingGUI as NoSimMeasuringGUI,
)


class TestMeasuringThreadingGUIHarmonic(unittest.TestCase):
    """Test class for harmonic MeasuringThreadingGUI."""

    def setUp(self):
        """Set up test environment before each test."""
        self.gui = HarmonicMeasuringGUI(
            host="ws://test:2303", freq=10.0, world_name="test_world"
        )
        self.gui.client = MagicMock()
        self.gui.client.sock.connected = True
        self.gui.update_gui = MagicMock()

    def test_initialization(self):
        """Test that the harmonic GUI initializes with correct parameters."""
        self.assertEqual(self.gui.host, "ws://test:2303")
        self.assertEqual(self.gui.world_name, "test_world")
        self.assertAlmostEqual(self.gui.out_period, 0.1)
        self.assertEqual(self.gui.ideal_cycle, 80)
        self.assertEqual(self.gui.real_time_factor, 0)
        self.assertEqual(self.gui.iteration_counter, 0)
        self.assertTrue(self.gui.running)

    def test_rtf_callback_rounds_value(self):
        """Test that rtf_callback stores real_time_factor rounded to 2 decimals."""
        msg = MagicMock()
        msg.real_time_factor = 0.98765
        self.gui.rtf_callback(msg)
        self.assertEqual(self.gui.real_time_factor, 0.99)

    def test_measure_and_send_frequency(self):
        """Test real measure_and_send_frequency calculation and client send."""
        self.gui.iteration_counter = 10
        self.gui.real_time_factor = 0.95

        t0 = datetime(2026, 1, 1, 0, 0, 0)
        t1 = datetime(2026, 1, 1, 0, 0, 1)

        with (
            patch(
                "gui_interfaces.general.measuring_threading_gui_harmonic.datetime"
            ) as mock_dt,
            patch(
                "gui_interfaces.general.measuring_threading_gui_harmonic.time.sleep",
                side_effect=lambda _: setattr(self.gui, "running", False),
            ),
        ):
            mock_dt.now.side_effect = [t0, t1]
            self.gui.measure_and_send_frequency()

        self.assertEqual(self.gui.iteration_counter, 0)
        expected = {
            "brain": 10.0,
            "gui": 12.5,
            "rtf": 0.95,
            "fps": -1,
            "lat": -1,
        }
        self.assertEqual(self.gui.frequency_message, expected)
        self.gui.client.send.assert_called_once()
        sent_payload = json.loads(self.gui.client.send.call_args[0][0])
        self.assertEqual(sent_payload, expected)

    def test_measure_and_send_frequency_zero_iterations(self):
        """Test measure_and_send_frequency handles zero iterations safely."""
        self.gui.iteration_counter = 0

        t0 = datetime(2026, 1, 1, 0, 0, 0)
        t1 = datetime(2026, 1, 1, 0, 0, 2)

        with (
            patch(
                "gui_interfaces.general.measuring_threading_gui_harmonic.datetime"
            ) as mock_dt,
            patch(
                "gui_interfaces.general.measuring_threading_gui_harmonic.time.sleep",
                side_effect=lambda _: setattr(self.gui, "running", False),
            ),
        ):
            mock_dt.now.side_effect = [t0, t1]
            self.gui.measure_and_send_frequency()

        self.assertEqual(self.gui.frequency_message["brain"], 0)
        self.assertEqual(self.gui.frequency_message["gui"], 12.5)
        self.gui.client.send.assert_called_once()

    def test_gui_in_thread_messages(self):
        """Test ack, start, and unsupported incoming messages."""
        self.gui.ack = False
        self.gui.gui_in_thread(None, "ack")
        self.assertTrue(self.gui.ack)
        self.assertFalse(self.gui.ack_frontend)

        self.gui.gui_in_thread(None, "start")
        self.assertTrue(self.gui.ack_frontend)

        with patch(
            "gui_interfaces.general.measuring_threading_gui_harmonic.LogManager.logger.error"
        ) as mock_error:
            self.gui.gui_in_thread(None, "unknown")
            mock_error.assert_called_once_with("Unsupported msg")

    def test_send_to_client_disconnected_does_not_send(self):
        """Test send_to_client skips sending when socket is disconnected."""
        self.gui.client.sock.connected = False
        self.gui.send_to_client("hello")
        self.gui.client.send.assert_not_called()


class TestMeasuringThreadingGUINoSim(unittest.TestCase):
    """Test class for no_sim MeasuringThreadingGUI."""

    def setUp(self):
        """Set up test environment before each test."""
        self.gui = NoSimMeasuringGUI(host="ws://test:2303", freq=20.0)
        self.gui.client = MagicMock()
        self.gui.client.sock.connected = True
        self.gui.update_gui = MagicMock()

    def test_initialization(self):
        """Test that the no_sim GUI initializes with correct defaults."""
        self.assertEqual(self.gui.host, "ws://test:2303")
        self.assertAlmostEqual(self.gui.out_period, 0.05)
        self.assertEqual(self.gui.real_time_factor, -1)
        self.assertEqual(self.gui.fps, 0)
        self.assertEqual(self.gui.lat, 0)
        self.assertEqual(self.gui.iteration_counter, 0)

    def test_measure_and_send_frequency(self):
        """Test real measure_and_send_frequency in no_sim GUI."""
        self.gui.iteration_counter = 20

        t0 = datetime(2026, 1, 1, 0, 0, 0)
        t1 = datetime(2026, 1, 1, 0, 0, 2)

        with (
            patch(
                "gui_interfaces.general.measuring_threading_gui_no_sim.datetime"
            ) as mock_dt,
            patch(
                "gui_interfaces.general.measuring_threading_gui_no_sim.time.sleep",
                side_effect=lambda _: setattr(self.gui, "running", False),
            ),
        ):
            mock_dt.now.side_effect = [t0, t1]
            self.gui.measure_and_send_frequency()

        self.assertEqual(self.gui.iteration_counter, 0)
        expected = {
            "brain": 10.0,
            "gui": 12.5,
            "rtf": -1,
            "fps": 0,
            "lat": 0,
        }
        self.assertEqual(self.gui.frequency_message, expected)
        self.gui.client.send.assert_called_once()
        sent_payload = json.loads(self.gui.client.send.call_args[0][0])
        self.assertEqual(sent_payload, expected)

    def test_gui_in_thread_messages(self):
        """Test ack, start, and unsupported messages in no_sim GUI."""
        self.gui.ack = False
        self.gui.gui_in_thread(None, "ack")
        self.assertTrue(self.gui.ack)

        self.gui.gui_in_thread(None, "start")
        self.assertTrue(self.gui.ack_frontend)

        with patch(
            "gui_interfaces.general.measuring_threading_gui_no_sim.LogManager.logger.error"
        ) as mock_error:
            self.gui.gui_in_thread(None, "unknown")
            mock_error.assert_called_once_with("Unsupported msg")
