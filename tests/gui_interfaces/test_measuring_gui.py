"""Tests for MeasuringThreadingGUI implementations."""

import asyncio
import datetime
import importlib
import json
import os
import sys
import types
import unittest
from unittest.mock import AsyncMock, MagicMock, patch

# Ensure gui_interfaces package is importable when running tests directly
_GUI_INTERFACES_PATH = os.path.abspath(
    os.path.join(os.path.dirname(__file__), "..", "..", "common", "gui_interfaces")
)
if _GUI_INTERFACES_PATH not in sys.path:
    sys.path.insert(0, _GUI_INTERFACES_PATH)

_HARMONIC_MODULE = "gui_interfaces.general.measuring_threading_gui_harmonic"
_NO_SIM_MODULE = "gui_interfaces.general.measuring_threading_gui_no_sim"


def _build_missing_stubs():
    """Return stub modules only for optional runtime deps not installed."""
    stubs = {}

    def _ensure_stub(name, attrs=None):
        if name in sys.modules:
            return
        try:
            importlib.import_module(name)
        except ModuleNotFoundError:
            mod = types.ModuleType(name)
            for key, value in (attrs or {}).items():
                setattr(mod, key, value)
            stubs[name] = mod

    _ensure_stub("gz")
    _ensure_stub("gz.transport", {"Node": MagicMock})
    _ensure_stub("gz.msgs")
    _ensure_stub("gz.msgs.world_stats_pb2", {"WorldStatistics": MagicMock})
    _ensure_stub("websockets")
    _ensure_stub("websockets.asyncio")
    _ensure_stub("websockets.asyncio.client", {"connect": MagicMock()})
    _ensure_stub("websockets.exceptions", {"ConnectionClosedOK": type("ConnectionClosedOK", (Exception,), {})})
    _ensure_stub("robotics_application_manager", {"LogManager": MagicMock()})
    return stubs


def _import_gui_module(module_name):
    """Import a MeasuringThreadingGUI module, stubbing missing runtime deps."""
    stubs = _build_missing_stubs()
    with patch.dict(sys.modules, stubs):
        if module_name in sys.modules:
            return sys.modules[module_name]
        return importlib.import_module(module_name)


class _MeasuringThreadingGUITestMixin:
    """Shared tests for harmonic and no-sim MeasuringThreadingGUI classes."""

    module_name = None
    expected_rtf = 0
    expected_fps = 0
    expected_lat = 0

    @classmethod
    def setUpClass(cls):
        cls.gui_module = _import_gui_module(cls.module_name)
        cls.gui_cls = cls.gui_module.MeasuringThreadingGUI

    def setUp(self):
        self.gui = self.gui_cls(host="ws://test:2303", freq=10.0)
        self.gui.client = AsyncMock()
        self.gui.update_gui = AsyncMock()

    def test_initialization(self):
        """Test that the GUI initializes with expected parameters."""
        self.assertEqual(self.gui.host, "ws://test:2303")
        self.assertEqual(self.gui.out_period, 0.1)  # 1 / 10Hz
        self.assertEqual(self.gui.ideal_cycle, 80)  # in ms
        self.assertEqual(self.gui.iteration_counter, 0)
        self.assertEqual(self.gui.real_time_factor, self.expected_rtf)
        self.assertEqual(self.gui.fps, self.expected_fps)
        self.assertEqual(self.gui.lat, self.expected_lat)

    async def test_measure_and_send_frequency(self):
        """Test the real measure_and_send_frequency coroutine over one cycle."""
        self.gui.iteration_counter = 10
        self.gui.ideal_cycle = 100  # 10Hz target (1000ms / 100ms)
        self.gui.real_time_factor = 0.85

        t0 = datetime.datetime(2026, 1, 1, 0, 0, 0)
        t1 = datetime.datetime(2026, 1, 1, 0, 0, 1)  # 1000ms elapsed

        sleep_calls = 0

        async def stop_after_one_iteration(_delay):
            nonlocal sleep_calls
            sleep_calls += 1
            if sleep_calls > 1:
                raise asyncio.CancelledError

        with (
            patch.object(self.gui_module, "datetime") as mock_datetime,
            patch.object(
                self.gui_module.asyncio,
                "sleep",
                side_effect=stop_after_one_iteration,
            ),
        ):
            mock_datetime.now.side_effect = [t0, t1]

            with self.assertRaises(asyncio.CancelledError):
                await self.gui.measure_and_send_frequency()

        # 10 iterations in 1000ms => 10.0Hz brain frequency
        self.assertEqual(self.gui.frequency_message["brain"], 10.0)
        self.assertEqual(self.gui.frequency_message["gui"], 10.0)
        self.assertEqual(self.gui.frequency_message["rtf"], 0.85)
        self.assertEqual(self.gui.frequency_message["fps"], self.expected_fps)
        self.assertEqual(self.gui.frequency_message["lat"], self.expected_lat)
        self.assertEqual(self.gui.iteration_counter, 0)

        self.gui.client.send.assert_awaited_once()
        sent_payload = json.loads(self.gui.client.send.await_args.args[0])
        self.assertEqual(sent_payload, self.gui.frequency_message)

    async def test_measure_and_send_frequency_zero_iterations(self):
        """Test that zero iterations reports 0 brain frequency without crashing."""
        self.gui.iteration_counter = 0

        t0 = datetime.datetime(2026, 1, 1, 0, 0, 0)
        t1 = datetime.datetime(2026, 1, 1, 0, 0, 2)

        sleep_calls = 0

        async def stop_after_one_iteration(_delay):
            nonlocal sleep_calls
            sleep_calls += 1
            if sleep_calls > 1:
                raise asyncio.CancelledError

        with (
            patch.object(self.gui_module, "datetime") as mock_datetime,
            patch.object(
                self.gui_module.asyncio,
                "sleep",
                side_effect=stop_after_one_iteration,
            ),
        ):
            mock_datetime.now.side_effect = [t0, t1]

            with self.assertRaises(asyncio.CancelledError):
                await self.gui.measure_and_send_frequency()

        self.assertEqual(self.gui.frequency_message["brain"], 0)
        self.assertEqual(self.gui.iteration_counter, 0)
        self.gui.client.send.assert_awaited_once()

    async def test_frequency_message(self):
        """Test that send_to_client awaits sending JSON frequency messages."""
        self.gui.frequency_message["brain"] = 9.5
        self.gui.ideal_cycle = 100
        message = json.dumps(self.gui.frequency_message)

        await self.gui.send_to_client(message)

        self.gui.client.send.assert_awaited_once_with(message)
        actual_data = json.loads(self.gui.client.send.await_args.args[0])
        self.assertEqual(actual_data["brain"], 9.5)

    async def test_send_to_client_no_client(self):
        """Test that send_to_client is a safe no-op when client is None."""
        self.gui.client = None
        await self.gui.send_to_client(json.dumps({"brain": 0}))


class TestMeasuringThreadingGUIHarmonic(
    _MeasuringThreadingGUITestMixin, unittest.IsolatedAsyncioTestCase
):
    """Tests for measuring_threading_gui_harmonic.MeasuringThreadingGUI."""

    module_name = _HARMONIC_MODULE
    expected_rtf = 0
    expected_fps = -1
    expected_lat = -1


class TestMeasuringThreadingGUINoSim(
    _MeasuringThreadingGUITestMixin, unittest.IsolatedAsyncioTestCase
):
    """Tests for measuring_threading_gui_no_sim.MeasuringThreadingGUI."""

    module_name = _NO_SIM_MODULE
    expected_rtf = -1
    expected_fps = 0
    expected_lat = 0

