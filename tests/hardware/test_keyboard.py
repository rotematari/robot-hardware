"""Contracts for Robotiq keyboard actuation."""

from __future__ import annotations

from contextlib import contextmanager
from typing import Any

import pytest

from robot_hardware.robotiq import RobotiqConfig, cli, keyboard


@pytest.mark.contract
def test_parse_sequence_maps_letters_and_arrows() -> None:
    """Known keys must map to named commands; other bytes are ignored."""
    assert keyboard.parse_sequence(b"o") == "open"
    assert keyboard.parse_sequence(b"C") == "close"
    assert keyboard.parse_sequence(b"\x1b[A") == "step_open"
    assert keyboard.parse_sequence(b"\x1b[B") == "step_close"
    assert keyboard.parse_sequence(b"\x1b[D") == "force_down"
    assert keyboard.parse_sequence(b"\x1b[C") == "force_up"
    assert keyboard.parse_sequence(b"q") == "quit"
    assert keyboard.parse_sequence(b"\x03") == "quit"
    assert keyboard.parse_sequence(b"x") is None


class FakeActuator:
    """Record SDK actuation calls without touching serial transport."""

    def __init__(self) -> None:
        self.calls: list[tuple[object, ...]] = []
        self.snapshot = {"gACT": 1, "gPO": 10, "gPR": 10, "gCU": 0, "gOBJ": 0}

    def activate(self) -> None:
        self.calls.append(("activate",))
        self.snapshot["gPO"] = 0

    def move(
        self,
        position: int,
        speed: int = 255,
        force: int = 255,
        wait: bool = True,
        **_: object,
    ) -> None:
        self.calls.append(("move", position, speed, force, wait))
        self.snapshot["gPR"] = position
        self.snapshot["gPO"] = position

    def status(self, *, refreshStatus: bool) -> dict[str, int]:
        self.calls.append(("status", refreshStatus))
        return dict(self.snapshot)

    def stop(self) -> None:
        self.calls.append(("stop",))


@pytest.mark.contract
def test_session_open_close_and_steps_issue_wait_false_moves() -> None:
    """Open, close, and arrow steps must dispatch SDK moves without waiting."""
    gripper = FakeActuator()
    settings = keyboard.KeyboardSettings(
        open_position=5,
        open_speed=40,
        open_force=50,
        close_position=200,
        close_speed=60,
        close_force=70,
        speed=30,
        position_step=10,
        force_step=15,
        force=80,
    )
    session = keyboard.KeyboardSession(gripper, settings)

    session.start()
    assert gripper.calls[0] == ("activate",)

    assert session.handle("open") is True
    assert gripper.calls[-1] == ("move", 5, 40, 50, False)

    assert session.handle("close") is True
    assert gripper.calls[-1] == ("move", 200, 60, 70, False)

    assert session.handle("step_open") is True
    assert gripper.calls[-1] == ("move", 190, 30, 70, False)

    assert session.handle("step_close") is True
    assert gripper.calls[-1] == ("move", 200, 30, 70, False)


@pytest.mark.contract
def test_session_force_arrows_reissue_current_target() -> None:
    """Left and right must clamp live force and resend the current position."""
    gripper = FakeActuator()
    session = keyboard.KeyboardSession(
        gripper,
        keyboard.KeyboardSettings(
            open_position=0,
            close_position=255,
            close_force=20,
            speed=25,
            force_step=15,
        ),
    )
    session.start()
    session.handle("close")
    session.handle("force_down")
    session.handle("force_up")
    session.handle("force_up")

    moves = [call for call in gripper.calls if call[0] == "move"]
    assert moves[-3:] == [
        ("move", 255, 25, 5, False),
        ("move", 255, 25, 20, False),
        ("move", 255, 25, 35, False),
    ]


@pytest.mark.contract
def test_session_quit_stops_without_a_move() -> None:
    """Quit must request an SDK stop and end the key loop."""
    gripper = FakeActuator()
    session = keyboard.KeyboardSession(gripper, keyboard.KeyboardSettings())
    session.start()

    assert session.handle("quit") is False
    assert gripper.calls[-1] == ("stop",)


@pytest.mark.contract
def test_keyboard_cli_activates_and_plays_injected_keys(
    monkeypatch: pytest.MonkeyPatch, capsys: Any
) -> None:
    """The keyboard command must connect, activate, then apply injected keys."""
    gripper = FakeActuator()

    @contextmanager
    def fake_connected(config: RobotiqConfig):
        assert config.port == "/dev/ttyUSB2"
        yield gripper

    monkeypatch.setattr(cli, "connected_gripper", fake_connected)
    monkeypatch.setattr(keyboard, "iter_terminal_commands", lambda: iter(["open", "quit"]))

    assert cli.main(["keyboard", "--port", "/dev/ttyUSB2"]) == 0
    assert ("activate",) in gripper.calls
    assert ("move", 0, 128, 128, False) in gripper.calls
    assert ("stop",) in gripper.calls
    assert capsys.readouterr().err == ""
