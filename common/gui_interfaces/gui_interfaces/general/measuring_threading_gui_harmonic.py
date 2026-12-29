from collections import deque
from datetime import datetime
import json
import threading
import time
import traceback
from websockets.asyncio.client import connect
from websockets.exceptions import ConnectionClosedOK
import asyncio
import sys

from gz.transport import Node
from gz.msgs.world_stats_pb2 import WorldStatistics

sys.path.insert(0, "/RoboticsApplicationManager")

from robotics_application_manager import LogManager

# Seconds without an ack to consider it lost, less than the 2 seconds between frequency messages
LOST_ACK_TIME = 1.5


class MeasuringThreadingGUI:
    """GUI interface using threading and measuring RTF data:

    self.start() needs to be called at the end of the init method\n
    The update_gui(self) method needs to be implemented
    """

    def __init__(self, host="ws://127.0.0.1:2303", freq=30.0, world_name="default"):

        # Execution control vars
        self.out_period = 1.0 / freq

        # Messages waiting for their ack, as (time sent, sent by gui_out_thread)
        self.unacked = deque()
        self.out_task = None
        self.ack_frontend = False
        self.ack_lock = threading.Lock()
        self.last_error = None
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

    @property
    def ack(self):
        """True when the browser has acked everything sent by gui_out_thread"""
        return not any(from_out_thread for _, from_out_thread in self.unacked)

    @ack.setter
    def ack(self, received):
        """The browser acks all the messages in order, also the frequencies, so each ack is for the oldest one"""
        if not received:
            return
        # Skip the ones that were never acked, for example because the browser was not listening
        while len(self.unacked) > 1 and (
            time.monotonic() - self.unacked[0][0] > LOST_ACK_TIME
        ):
            self.unacked.popleft()
        if self.unacked:
            self.unacked.popleft()

    def start(self):
        # Initialize and start the WebSocket client thread
        threading.Thread(
            target=self.launch_websocket, name="websocket_thread", daemon=True
        ).start()

        # Initialize and start the RTF thread
        threading.Thread(
            target=self.get_real_time_factor, name="rtf_thread", daemon=True
        ).start()

    async def task_start(self):
        task1 = asyncio.create_task(self.gui_out_thread())
        self.out_task = task1
        task2 = asyncio.create_task(self.measure_and_send_frequency())
        task3 = asyncio.create_task(self.run_websocket())

        # Must await them
        await asyncio.gather(task1, task2, task3)

    def rtf_callback(self, msg: WorldStatistics):
        with self.rtf_lock:
            self.real_time_factor = round(msg.real_time_factor, 2)

    def launch_websocket(self):
        asyncio.run(self.task_start())

    async def run_websocket(self):
        try:
            async with connect(self.host) as websocket:
                self.client = websocket

                async for raw_msg in websocket:
                    try:
                        await self.gui_in_thread(websocket, raw_msg)
                    except Exception as e:
                        self.report_error(e)
        except ConnectionClosedOK as e:
            pass
        finally:
            self.client = None

    def get_real_time_factor(self):
        """Continuously calculates the real-time factor."""

        node = Node()
        node.subscribe(
            WorldStatistics, f"/world/{self.world_name}/stats", self.rtf_callback
        )

        while True:
            time.sleep(1)

    async def measure_and_send_frequency(self):
        """Measures and sends the frequency of GUI updates and brain cycles."""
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

    # Process incoming messages to the GUI
    async def gui_in_thread(self, ws, message):

        # In this case, incoming msgs can only be acks
        if "ack" in message:
            with self.ack_lock:
                self.ack = True
        elif "start" in message:
            with self.ack_lock:
                self.ack_frontend = True
        else:
            LogManager.logger.error("Unsupported msg")

    def report_error(self, error):
        """Shows an error, for example of an image that can not be sent, without closing the connection.
        Only once when it repeats, as it can happen for every image."""
        if repr(error) != self.last_error:
            self.last_error = repr(error)
            traceback.print_exception(error)

    async def update_gui(self):
        """Prepares the data and calls the following method at the end to send it:\n
        · send_to_client(data)
        """
        pass

    # Process outcoming messages from the GUI
    async def gui_out_thread(self):
        while True:
            start_time = time.time()
            self.iteration_counter += 1

            # Check if a new map should be sent
            # Do not hold ack_lock while sending, gui_in_thread runs in this same thread and would block forever
            if self.ack_frontend and self.ack:
                try:
                    await self.update_gui()
                except Exception as e:
                    self.report_error(e)

            # Maintain desired frequency
            elapsed = time.time() - start_time
            sleep_time = max(0, self.out_period - elapsed)
            await asyncio.sleep(sleep_time)

    async def send_to_client(self, msg):
        if self.client:
            # Before the start message the browser may not be sending acks
            if self.ack_frontend:
                self.unacked.append(
                    (time.monotonic(), asyncio.current_task() is self.out_task)
                )
            try:
                await self.client.send(msg)
            except Exception as e:
                LogManager.logger.info(f"Error sending message: {e}")
