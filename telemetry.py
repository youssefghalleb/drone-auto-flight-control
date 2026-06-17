"""Local telemetry and command interface.

The default implementation is in-process and queue based. It preserves the
contract needed by a later WebSocket or ZeroMQ adapter without requiring a
network dependency for the MVP.
"""

from __future__ import annotations

import queue
import threading
import time
from abc import ABC, abstractmethod
from dataclasses import asdict, dataclass
from typing import Callable, Dict, Optional


COMMANDS = {
    "START_MISSION",
    "PAUSE",
    "RESUME",
    "RETURN_TO_DOCK",
    "EMERGENCY_HOVER",
    "RESET_SIMULATION",
}


@dataclass
class DroneTelemetry:
    position: list[float]
    velocity: list[float]
    yaw: float
    battery: float
    mission_status: str
    coverage_percent: float


class CommandInterface(ABC):
    @abstractmethod
    def send_command(self, command: str) -> None:
        raise NotImplementedError

    @abstractmethod
    def poll_command(self) -> Optional[str]:
        raise NotImplementedError


class TelemetryPublisher(ABC):
    @abstractmethod
    def publish(self, telemetry: DroneTelemetry) -> None:
        raise NotImplementedError


class LocalQueueCommandInterface(CommandInterface, TelemetryPublisher):
    def __init__(self) -> None:
        self.commands: "queue.Queue[str]" = queue.Queue()
        self.latest: Optional[Dict] = None
        self._running = False
        self._thread: Optional[threading.Thread] = None

    def send_command(self, command: str) -> None:
        command = command.upper()
        if command in COMMANDS:
            self.commands.put(command)

    def poll_command(self) -> Optional[str]:
        try:
            return self.commands.get_nowait()
        except queue.Empty:
            return None

    def publish(self, telemetry: DroneTelemetry) -> None:
        self.latest = asdict(telemetry)

    def start_console_publisher(self, get_telemetry: Callable[[], DroneTelemetry], dt: float) -> None:
        self._running = True

        def loop() -> None:
            while self._running:
                data = get_telemetry()
                self.publish(data)
                print(
                    f"TEL status={data.mission_status} pos={data.position} "
                    f"battery={data.battery:.1f}% coverage={data.coverage_percent:.1f}%"
                )
                time.sleep(dt)

        self._thread = threading.Thread(target=loop, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._running = False
        if self._thread:
            self._thread.join(timeout=0.5)


class FutureWebSocketAdapter(CommandInterface, TelemetryPublisher):
    """Placeholder for a future local dashboard/control-center adapter."""

    def send_command(self, command: str) -> None:
        raise NotImplementedError("WebSocket adapter is intentionally not implemented in this batch.")

    def poll_command(self) -> Optional[str]:
        raise NotImplementedError("WebSocket adapter is intentionally not implemented in this batch.")

    def publish(self, telemetry: DroneTelemetry) -> None:
        raise NotImplementedError("WebSocket adapter is intentionally not implemented in this batch.")


class FutureMQTTAdapter(CommandInterface, TelemetryPublisher):
    """Placeholder for future smart-home event messaging."""

    def send_command(self, command: str) -> None:
        raise NotImplementedError("MQTT adapter is intentionally not implemented in this batch.")

    def poll_command(self) -> Optional[str]:
        raise NotImplementedError("MQTT adapter is intentionally not implemented in this batch.")

    def publish(self, telemetry: DroneTelemetry) -> None:
        raise NotImplementedError("MQTT adapter is intentionally not implemented in this batch.")


class FutureBluetoothAdapter(CommandInterface, TelemetryPublisher):
    """Placeholder for future short-range local control."""

    def send_command(self, command: str) -> None:
        raise NotImplementedError("Bluetooth adapter is intentionally not implemented in this batch.")

    def poll_command(self) -> Optional[str]:
        raise NotImplementedError("Bluetooth adapter is intentionally not implemented in this batch.")

    def publish(self, telemetry: DroneTelemetry) -> None:
        raise NotImplementedError("Bluetooth adapter is intentionally not implemented in this batch.")


TelemetryBus = LocalQueueCommandInterface
