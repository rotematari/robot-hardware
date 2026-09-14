"""Configure and scope a Python Robotiq connection over USB/RS-485."""

from __future__ import annotations

import tomllib
from collections.abc import Iterator
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from pyrobotiqgripper import RobotiqGripper


@dataclass(frozen=True)
class RobotiqConfig:
    """Select an explicit serial endpoint and its Modbus settings."""

    port: str
    device_id: int = 9
    baudrate: int = 115200

    def __post_init__(self) -> None:
        if not isinstance(self.port, str) or not self.port.strip():
            raise ValueError("port must be an explicit nonempty serial path")
        if self.port.strip().lower() == "auto":
            raise ValueError("automatic port probing is disabled; select an explicit port")
        if type(self.device_id) is not int or not 1 <= self.device_id <= 247:
            raise ValueError("device_id must be an integer from 1 to 247")
        if type(self.baudrate) is not int or self.baudrate <= 0:
            raise ValueError("baudrate must be a positive integer")

    @classmethod
    def from_toml(cls, path: str | Path) -> RobotiqConfig:
        """Load explicit settings from a TOML file's robotiq table."""
        with Path(path).open("rb") as stream:
            data = tomllib.load(stream)
        table = data.get("robotiq")
        if not isinstance(table, dict):
            raise ValueError("configuration requires a [robotiq] table")
        return cls(**table)


@contextmanager
def connected_gripper(config: RobotiqConfig) -> Iterator[RobotiqGripper]:
    """Yield the upstream SDK handle and disconnect on context exit.

    Construction connects and reads status, without activating or moving fingers.
    Upstream constructor failures propagate before a handle is available. The
    caller controls all actuation explicitly through the yielded SDK object.
    """
    try:
        from pyrobotiqgripper import RobotiqGripper
    except ModuleNotFoundError as exc:
        raise ModuleNotFoundError(
            "Install the gripper extra with `uv sync --extra robotiq` "
            "or use the standalone environment in docs/hardware-setup.md"
        ) from exc

    gripper = RobotiqGripper(
        com_port=config.port,
        device_id=config.device_id,
        baudrate=config.baudrate,
        connection_type="RTU",
    )
    try:
        yield gripper
    finally:
        gripper.disconnect()
