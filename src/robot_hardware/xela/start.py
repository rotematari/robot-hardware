"""Start xela_server with the gripper open, so its zero is taken with the pads unloaded.

xela_server reports forces relative to the state at its start. Starting it while the
gripper holds something bakes that load into every later reading. The sequence here is:
check the CAN link, open the gripper through the running ROS 2 driver, restart the
server, then confirm the pads read near zero.
"""

from __future__ import annotations

import contextlib
import math
import os
import re
import shlex
import signal
import subprocess
import time
import tomllib
from collections.abc import Callable, Sequence
from dataclasses import dataclass, field
from pathlib import Path
from typing import Protocol

import numpy as np

from robot_hardware.xela.stream import (
    XelaConfig,
    XelaSensorDropout,
    XelaSensorFrame,
    connected_stream,
)

# Site defaults. The [xela_start] table of the XELA TOML overrides each one.
DEFAULT_SERVER = Path.home() / "xela" / "xela_server"
DEFAULT_ROS_SETUP = ("/opt/ros/jazzy/setup.bash",)
DEFAULT_GRIPPER_NODE = "/robotiq_gripper"
DEFAULT_OPEN_TOLERANCE_M = 0.002
DEFAULT_ZERO_TOLERANCE_N = 0.05


@dataclass(frozen=True)
class StartOptions:
    """Site settings, read from the optional [xela_start] table of the XELA TOML."""

    server: Path = DEFAULT_SERVER
    ros_setup: tuple[str, ...] = field(default=DEFAULT_ROS_SETUP)
    gripper_node: str = DEFAULT_GRIPPER_NODE
    zero_tolerance_n: float = DEFAULT_ZERO_TOLERANCE_N

    def __post_init__(self) -> None:
        if (
            isinstance(self.zero_tolerance_n, bool)
            or not isinstance(self.zero_tolerance_n, (int, float))
            or not math.isfinite(self.zero_tolerance_n)
            or self.zero_tolerance_n <= 0
        ):
            raise ValueError("zero_tolerance_n must be a positive, finite number")
        _checked_node(self.gripper_node)

    @classmethod
    def from_toml(cls, path: str | Path) -> StartOptions:
        path = Path(path)
        with path.open("rb") as handle:
            table = tomllib.load(handle).get("xela_start", {})
        if not isinstance(table, dict):
            raise ValueError("xela_start must be a table")
        unknown = sorted(set(table) - {"server", "ros_setup", "gripper_node", "zero_tolerance_n"})
        if unknown:
            raise ValueError(f"unknown xela_start setting: {unknown[0]}")

        def resolve(value: object) -> Path:
            if not isinstance(value, str) or not value.strip():
                raise ValueError("xela_start paths must be non-empty strings")
            # Relative paths are relative to the file that names them.
            return (path.parent / Path(value).expanduser()).resolve()

        values: dict[str, object] = {}
        if "server" in table:
            values["server"] = resolve(table["server"])
        if "ros_setup" in table:
            if not isinstance(table["ros_setup"], list):
                raise ValueError("xela_start.ros_setup must be a list of paths")
            values["ros_setup"] = tuple(str(resolve(item)) for item in table["ros_setup"])
        for key in ("gripper_node", "zero_tolerance_n"):
            if key in table:
                values[key] = table[key]
        return cls(**values)  # pyright: ignore[reportArgumentType]


_NODE_NAME = re.compile(r"/[A-Za-z_][A-Za-z0-9_]*(/[A-Za-z_][A-Za-z0-9_]*)*")


def _checked_node(name: object) -> str:
    """A ROS node name is put on a shell command line, so it must be a plain name."""
    if not isinstance(name, str) or not _NODE_NAME.fullmatch(name):
        raise ValueError("gripper_node must be an absolute ROS node name such as /robotiq_gripper")
    return name


class StartError(RuntimeError):
    """A start step could not be completed; nothing after it was attempted."""


@dataclass(frozen=True)
class GripperState:
    width: float
    stroke: float
    connected: bool
    activated: bool
    moving: bool
    fault_code: int
    object_detected: bool = False


class Gripper(Protocol):
    def state(self) -> GripperState: ...

    def open(self, width: float) -> None:
        """Move to an opening width in metres and return when the motion has ended."""
        ...


def _mm(metres: float) -> str:
    return f"{metres * 1000:.0f} mm"


def _refuse_unless_trustworthy(state: GripperState) -> None:
    if not state.connected:
        raise StartError("the gripper is not communicating with its driver")
    if state.fault_code:
        raise StartError(f"the gripper reports fault {state.fault_code}; clear it first")
    if not state.activated:
        raise StartError(
            "the gripper is not activated; activate it first (activation moves the fingers)"
        )
    if state.moving:
        raise StartError("the gripper is moving; wait for it to stop")


def ensure_gripper_open(
    gripper: Gripper,
    *,
    tolerance_m: float = DEFAULT_OPEN_TOLERANCE_M,
    say: Callable[[str], None] = print,
) -> bool:
    """Open the gripper to its full stroke if it is not there; return whether it moved."""
    before = gripper.state()
    _refuse_unless_trustworthy(before)
    if before.width >= before.stroke - tolerance_m:
        say(f"Gripper is open ({_mm(before.width)}).")
        return False
    say(f"Opening the gripper from {_mm(before.width)} to {_mm(before.stroke)}.")
    gripper.open(before.stroke)
    # A width near the stroke is not enough: a stale status after a lost link, or
    # fingers stopped by an obstruction, can show the same number.
    after = gripper.state()
    _refuse_unless_trustworthy(after)
    if after.object_detected:
        raise StartError(f"the gripper met an obstruction while opening (now {_mm(after.width)})")
    if after.width < after.stroke - tolerance_m:
        raise StartError(
            f"the gripper is still {_mm(after.width)} after the open command; "
            "something may be blocking it"
        )
    return True


def start_sensors(
    *,
    link_is_up: Callable[[], bool],
    gripper: Gripper | None,
    restart_server: Callable[[], None],
    max_force_n: Callable[[], float],
    no_gripper: bool = False,
    zero_tolerance_n: float = DEFAULT_ZERO_TOLERANCE_N,
    say: Callable[[str], None] = print,
) -> int:
    """Run the start sequence; return 0 when the pads read zero afterwards, else 1."""
    if not link_is_up():
        raise StartError(
            "can0 is not up; plug in the CAN adapter (one-time setup: system/xela-can/README.md)"
        )
    if gripper is not None:
        ensure_gripper_open(gripper, say=say)
    elif no_gripper:
        say("No gripper check (--no-gripper): make sure nothing touches the pads.")
    else:
        raise StartError("no gripper to open; pass --no-gripper to start without the check")
    say("Restarting xela_server.")
    restart_server()
    force = max_force_n()
    if force > zero_tolerance_n:
        say(
            f"FAILED: a taxel reads {force:.2f} N right after the start "
            f"(limit {zero_tolerance_n:.2f} N). Something is touching the pads; "
            "clear them and run start again."
        )
        return 1
    say(f"XELA sensors started; largest reading {force:.3f} N.")
    return 0


class RosGripper:
    """Read and command the gripper through the running robotiq_gripper_driver node.

    The node owns the serial port, so this goes through its status topic and its
    gripper action with the `ros2` command-line tool; no ROS package is imported.
    """

    def __init__(
        self,
        *,
        setup_files: Sequence[str] = DEFAULT_ROS_SETUP,
        node: str = DEFAULT_GRIPPER_NODE,
        run: Callable[..., subprocess.CompletedProcess[str]] = subprocess.run,
    ) -> None:
        self.setup_files = tuple(setup_files)
        self.node = _checked_node(node)
        self._run = run

    def _ros2(self, command: str, timeout_s: float) -> subprocess.CompletedProcess[str]:
        script = "".join(f"source {shlex.quote(path)} && " for path in self.setup_files) + command
        try:
            return self._run(
                ["bash", "-c", script], capture_output=True, text=True, timeout=timeout_s
            )
        except subprocess.TimeoutExpired:
            return subprocess.CompletedProcess([], 124, "", "timed out")

    def state(self) -> GripperState:
        topic = shlex.quote(f"{self.node}/status")
        done = self._ros2(f"timeout 8 ros2 topic echo --once {topic}", 15.0)
        if done.returncode != 0:
            raise StartError(
                f"no status from the gripper driver at {self.node}; "
                "start the driver, or pass --no-gripper"
            )
        import yaml

        try:
            message = next(iter(yaml.safe_load_all(done.stdout)), None)
            if not isinstance(message, dict):
                raise TypeError("not a status message")
            return GripperState(
                width=float(message["width"]),
                stroke=float(message["stroke"]),
                connected=bool(message["connected"]),
                activated=bool(message["activated"]),
                moving=bool(message["moving"]),
                fault_code=int(message["fault_code"]),
                object_detected=bool(message["object_detected"]),
            )
        except (yaml.YAMLError, KeyError, TypeError, ValueError) as exc:
            raise StartError(f"unexpected gripper status message: {exc}") from exc

    def open(self, width: float) -> None:
        goal = f"{{command: {{position: [{width:g}]}}}}"
        action = shlex.quote(f"{self.node}/gripper_cmd")
        done = self._ros2(
            f"ros2 action send_goal {action} "
            f"control_msgs/action/ParallelGripperCommand {shlex.quote(goal)}",
            30.0,
        )
        # The driver also finishes a motion that stalled on an obstruction as
        # SUCCEEDED; only the result's reached_goal says the width was reached.
        if (
            done.returncode != 0
            or "SUCCEEDED" not in done.stdout
            or not re.search(r"reached_goal:\s*true\b", done.stdout, re.IGNORECASE)
        ):
            detail = (done.stdout + done.stderr).strip().splitlines()
            raise StartError(
                "the gripper open command did not complete" + (f": {detail[-1]}" if detail else "")
            )


def can_link_is_up(interface: str = "can0") -> bool:
    done = subprocess.run(
        ["ip", "-br", "link", "show", interface], capture_output=True, text=True, check=False
    )
    return done.returncode == 0 and "UP" in done.stdout.split()


def _server_pids() -> list[int]:
    done = subprocess.run(
        ["pgrep", "-x", "xela_server"], capture_output=True, text=True, check=False
    )
    return [int(pid) for pid in done.stdout.split()]


def restart_xela_server(
    executable: Path = DEFAULT_SERVER, *, log_path: Path | None = None, stop_timeout_s: float = 10.0
) -> None:
    """Stop any running xela_server, then start one that outlives this command."""
    if not executable.is_file():
        raise StartError(f"xela_server not found at {executable}")
    for pid in _server_pids():
        with contextlib.suppress(ProcessLookupError):
            os.kill(pid, signal.SIGINT)
    deadline = time.monotonic() + stop_timeout_s
    while _server_pids():
        if time.monotonic() > deadline:
            raise StartError("the running xela_server did not stop")
        time.sleep(0.2)
    log_path = log_path or Path.home() / ".cache" / "xela" / "xela_server.log"
    log_path.parent.mkdir(parents=True, exist_ok=True)
    with log_path.open("w") as log:
        subprocess.Popen(
            [str(executable)],
            cwd=executable.parent,
            stdin=subprocess.DEVNULL,
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )


def _largest_force(sensors: Sequence[XelaSensorFrame]) -> float:
    largest = 0.0
    for sensor in sensors:
        force = None if sensor.calibrated is None else np.asarray(sensor.calibrated, dtype=float)
        if force is None or force.size != sensor.xyz.size or not np.isfinite(force).all():
            raise StartError(
                f"sensor {sensor.index} has no usable calibrated force; the zero cannot be checked"
            )
        largest = max(largest, float(np.abs(force).max()))
    return largest


def largest_force_after_start(
    config: XelaConfig, *, wait_s: float = 20.0, settle_s: float = 1.0
) -> float:
    """Wait for the new server's data, then return the largest calibrated |force| in N.

    Every snapshot read is measured, and at least one always is. While the server is
    still starting (refused, silent, closed, or no sensor data yet) the wait continues
    until wait_s has passed.
    """
    import websocket

    deadline = time.monotonic() + wait_s
    last_error: Exception | None = None
    while time.monotonic() < deadline:
        try:
            with connected_stream(config) as client:
                largest = _largest_force(client.read().sensors)
                settled = time.monotonic() + settle_s
                while time.monotonic() < settled:
                    largest = max(largest, _largest_force(client.read().sensors))
                return largest
        except StartError:
            raise
        except (OSError, websocket.WebSocketException, XelaSensorDropout, ValueError) as exc:
            last_error = exc
            time.sleep(0.5)
    raise StartError(f"no sensor data {wait_s:g} s after the start: {last_error}")
