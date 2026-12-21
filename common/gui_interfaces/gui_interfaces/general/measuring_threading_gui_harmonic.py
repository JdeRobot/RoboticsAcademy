"""Stream GUI frames and Gazebo timing data over a WebSocket."""

from datetime import datetime
import json
import threading
import time
from websockets.asyncio.client import connect
from websockets.exceptions import ConnectionClosedOK
import asyncio
import sys

from gz.transport import Node
from gz.msgs.world_stats_pb2 import WorldStatistics

sys.path.insert(0, "/RoboticsApplicationManager")

from robotics_application_manager import LogManager


class MeasuringThreadingGUI:
    """Send GUI updates and report the real-time factor from Gazebo.

    Implement the async update_gui method in a subclass. Call start once
    at the end of its constructor, after all frame data is ready.
    """

    def __init__(self, host="ws://127.0.0.1:2303", freq=30.0, world_name="default"):

        # Execution control vars
        self.out_period = 1.0 / freq

        self.ack = True
        self.ack_frontend = False
        self.ack_lock = threading.Lock()
        self.rtf_lock = threading.Lock()

        self.ideal_cycle = 80
        self.real_time_factor = 0
        self.frequency_message = {
            "brain": "",
            "gui": "",
            "rtf": "",
            "fps": "",
            "lat": "",
        }
        self.iteration_counter = 0
        self.fps = -1
        self.lat = -1

        self.host = host

        self.world_name = world_name
        self.client = None

    def start(self):
        """Start the WebSocket and Gazebo statistics threads."""
        threading.Thread(
            target=self.launch_websocket, name="websocket_thread", daemon=True
        ).start()

        threading.Thread(
            target=self.get_real_time_factor, name="rtf_thread", daemon=True
        ).start()

    async def task_start(self):
        """Run frame updates, frequency reports and message handling concurrently."""
        task1 = asyncio.create_task(self.gui_out_thread())
        task2 = asyncio.create_task(self.measure_and_send_frequency())
        task3 = asyncio.create_task(self.run_websocket())

        # Must await them
        await asyncio.gather(task1, task2, task3)

    def rtf_callback(self, msg: WorldStatistics):
        """Store the latest Gazebo real-time factor rounded to two decimals."""
        with self.rtf_lock:
            self.real_time_factor = round(msg.real_time_factor, 2)

    def launch_websocket(self):
        """Run the GUI tasks in a new event loop on the WebSocket thread."""
        asyncio.run(self.task_start())

    async def run_websocket(self):
        """Handle incoming messages and clear the client when the connection ends."""
        try:
            async with connect(self.host) as websocket:
                self.client = websocket

                async for raw_msg in websocket:
                    await self.gui_in_thread(websocket, raw_msg)
        except ConnectionClosedOK as e:
            pass
        finally:
            self.client = None

    def get_real_time_factor(self):
        """Subscribe to /world/<world_name>/stats and keep the subscriber alive."""
        node = Node()
        node.subscribe(
            WorldStatistics, f"/world/{self.world_name}/stats", self.rtf_callback
        )

        while True:
            time.sleep(0.001)

    async def measure_and_send_frequency(self):
        """Send timing statistics every two seconds.

        The brain rate counts loop iterations, including those waiting for
        an acknowledgement. The GUI rate comes from ideal_cycle in milliseconds.
        """
        previous_time = datetime.now()
        while True:
            await asyncio.sleep(2)
            current_time = datetime.now()
            dt = current_time - previous_time
            ms = (dt.days * 24 * 60 * 60 + dt.seconds) * 1000 + dt.microseconds / 1000.0
            previous_time = current_time
            measured_cycle = (
                ms / self.iteration_counter if self.iteration_counter > 0 else 0
            )
            self.iteration_counter = 0
            brain_frequency = (
                round(1000 / measured_cycle, 1) if measured_cycle != 0 else 0
            )
            gui_frequency = round(1000 / self.ideal_cycle, 1)

            with self.rtf_lock:
                self.frequency_message = {
                    "brain": brain_frequency,
                    "gui": gui_frequency,
                    "rtf": self.real_time_factor,
                    "fps": self.fps,
                    "lat": self.lat,
                }
            message = json.dumps(self.frequency_message)

            await self.send_to_client(message)

    async def gui_in_thread(self, ws, message):
        """Allow the first frame on start and the next frame on each ack."""
        if "ack" in message:
            with self.ack_lock:
                self.ack = True
        elif "start" in message:
            with self.ack_lock:
                self.ack_frontend = True
        else:
            LogManager.logger.error("Unsupported msg")

    async def update_gui(self):
        """Prepare one frame in a subclass and await self.send_to_client(data)."""
        pass

    async def gui_out_thread(self):
        """Run the output loop at the requested frequency in Hz.

        Wait for the frontend to send start before the first update. After
        each update, wait for an ack before sending another frame.
        """
        while True:
            start_time = time.time()
            self.iteration_counter += 1

            # Check if a new map should be sent
            with self.ack_lock:
                if self.ack_frontend and self.ack:
                    await self.update_gui()
                    self.ack = False

            # Maintain desired frequency
            elapsed = time.time() - start_time
            sleep_time = max(0, self.out_period - elapsed)
            await asyncio.sleep(sleep_time)

    async def send_to_client(self, msg):
        """Send a message on the active WebSocket and log send failures."""
        if self.client:
            try:
                await self.client.send(msg)
            except Exception as e:
                LogManager.logger.info(f"Error sending message: {e}")
