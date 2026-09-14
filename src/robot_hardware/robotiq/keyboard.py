"""Drive a connected Robotiq gripper from terminal keys."""

from __future__ import annotations

import os
import select
import sys
import termios
import tty
from collections.abc import Iterator, Mapping
from dataclasses import dataclass
from typing import Protocol, TextIO

_COMMANDS = {
    b"o": "open",
    b"O": "open",
    b"c": "close",
    b"C": "close",
    b"q": "quit",
    b"Q": "quit",
    b"\x03": "quit",
    b"\x1b[A": "step_open",
    b"\x1b[B": "step_close",
    b"\x1b[C": "force_up",
    b"\x1b[D": "force_down",
}

_BANNER = """Robotiq keyboard control
Activation moves the fingers through a full open and close. Keep them clear.
o open   c close   up/down step position   left/right change force   q quit
"""


class ActuatedGripper(Protocol):
    """SDK methods the keyboard session actually calls."""

    def activate(self) -> None: ...

    def move(
        self, position: int, speed: int = 255, force: int = 255, wait: bool = True
    ) -> None: ...

    def stop(self) -> None: ...

    def status(self, *, refreshStatus: bool) -> Mapping[str, object]: ...


@dataclass(frozen=True)
class KeyboardSettings:
    """Store raw 0..255 open, close, step, and force command levels."""

    open_position: int = 0
    open_speed: int = 128
    open_force: int = 128
    close_position: int = 255
    close_speed: int = 128
    close_force: int = 128
    speed: int = 128
    force: int = 128
    position_step: int = 8
    force_step: int = 16


def parse_sequence(sequence: bytes) -> str | None:
    """Return the command name for one key sequence, or None to ignore it."""
    return _COMMANDS.get(sequence)


def _read_sequence(fd: int) -> bytes | None:
    first = os.read(fd, 1)
    if not first:
        return None
    if first != b"\x1b":
        return first
    if not select.select([fd], [], [], 0.05)[0]:
        return first
    second = os.read(fd, 1)
    if second != b"[":
        return first + second
    if not select.select([fd], [], [], 0.05)[0]:
        return first + second
    return first + second + os.read(fd, 1)


def iter_terminal_commands() -> Iterator[str]:
    """Yield named commands from a raw interactive stdin until EOF."""
    if not sys.stdin.isatty():
        raise RuntimeError("keyboard control requires an interactive terminal")
    fd = sys.stdin.fileno()
    saved = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd)
        while True:
            sequence = _read_sequence(fd)
            if sequence is None:
                return
            command = parse_sequence(sequence)
            if command is not None:
                yield command
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, saved)


class KeyboardSession:
    """Map named key commands onto SDK activate, move, and stop calls."""

    def __init__(self, gripper: ActuatedGripper, settings: KeyboardSettings) -> None:
        self._gripper = gripper
        self.settings = settings
        self.position = settings.open_position
        self.force = settings.force

    def start(self) -> None:
        """Run the SDK activation routine, which moves the fingers."""
        self._gripper.activate()

    def handle(self, command: str) -> bool:
        """Apply one command and return False when the session should end."""
        settings = self.settings
        if command == "quit":
            self._gripper.stop()
            return False
        if command == "open":
            self.position = settings.open_position
            self.force = settings.open_force
            self._move(self.position, settings.open_speed, self.force)
        elif command == "close":
            self.position = settings.close_position
            self.force = settings.close_force
            self._move(self.position, settings.close_speed, self.force)
        elif command == "step_open":
            self.position = max(0, self.position - settings.position_step)
            self._move(self.position, settings.speed, self.force)
        elif command == "step_close":
            self.position = min(255, self.position + settings.position_step)
            self._move(self.position, settings.speed, self.force)
        elif command == "force_down":
            self.force = max(0, self.force - settings.force_step)
            self._move(self.position, settings.speed, self.force)
        elif command == "force_up":
            self.force = min(255, self.force + settings.force_step)
            self._move(self.position, settings.speed, self.force)
        return True

    def _move(self, position: int, speed: int, force: int) -> None:
        self._gripper.move(position, speed, force, wait=False)


def _format_status(session: KeyboardSession, gripper: ActuatedGripper) -> str:
    snapshot = gripper.status(refreshStatus=True)
    actual = snapshot.get("gPO", "-")
    current = snapshot.get("gCU", "-")
    object_status = snapshot.get("gOBJ", "-")
    return (
        f"target={session.position} force={session.force} "
        f"gPO={actual} gCU={current} gOBJ={object_status}"
    )


def run_session(
    gripper: ActuatedGripper,
    settings: KeyboardSettings,
    output: TextIO = sys.stdout,
) -> None:
    """Activate, then apply terminal commands until quit or EOF."""
    session = KeyboardSession(gripper, settings)
    print(_BANNER, file=output, flush=True)
    session.start()
    try:
        for command in iter_terminal_commands():
            if not session.handle(command):
                break
            print(_format_status(session, gripper), file=output, flush=True)
    finally:
        gripper.stop()
