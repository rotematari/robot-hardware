"""Contracts for starting xela_server with the gripper open, without hardware."""

from __future__ import annotations

import subprocess
from typing import Any

import pytest

from robot_hardware.xela import start
from robot_hardware.xela.start import GripperState, StartError

pytestmark = pytest.mark.contract

STROKE = 0.085


def state(width, **changes):
    values: dict[str, Any] = dict(
        width=width, stroke=STROKE, connected=True, activated=True, moving=False, fault_code=0
    )
    values.update(changes)
    return GripperState(**values)


class FakeGripper:
    def __init__(self, *states):
        self.states = list(states)
        self.opened_to = []

    def state(self):
        return self.states.pop(0) if len(self.states) > 1 else self.states[0]

    def open(self, width):
        self.opened_to.append(width)


def test_closed_gripper_is_opened_to_its_full_stroke():
    gripper = FakeGripper(state(0.010), state(0.084))
    said = []
    assert start.ensure_gripper_open(gripper, say=said.append) is True
    assert gripper.opened_to == [STROKE]
    assert "Opening the gripper" in said[0] and "10 mm" in said[0]


def test_open_gripper_is_left_alone():
    gripper = FakeGripper(state(0.084))
    assert start.ensure_gripper_open(gripper, say=lambda _: None) is False
    assert gripper.opened_to == []


@pytest.mark.parametrize(
    ("changes", "message"),
    [
        ({"connected": False}, "not communicating"),
        ({"activated": False}, "not activated"),
        ({"fault_code": 5}, "fault 5"),
        ({"moving": True}, "moving"),
    ],
)
def test_gripper_that_cannot_be_trusted_is_never_commanded(changes, message):
    gripper = FakeGripper(state(0.010, **changes))
    with pytest.raises(StartError, match=message):
        start.ensure_gripper_open(gripper, say=lambda _: None)
    assert gripper.opened_to == []


def test_gripper_that_stays_closed_after_the_command_is_an_error():
    gripper = FakeGripper(state(0.010), state(0.030))
    with pytest.raises(StartError, match="still 30 mm"):
        start.ensure_gripper_open(gripper, say=lambda _: None)


class Steps:
    """Record the order of the hardware steps and let each one be made to fail."""

    def __init__(self, *, link_up=True, forces=0.01, gripper=None):
        self.calls = []
        self.link_up = link_up
        self.forces = forces
        self.gripper = gripper or FakeGripper(state(0.084))

    def link(self):
        self.calls.append("link")
        return self.link_up

    def restart(self):
        self.calls.append("restart")

    def max_force(self):
        self.calls.append("force")
        return self.forces

    def run(self, **options):
        return start.start_sensors(
            link_is_up=self.link,
            gripper=options.pop("gripper", self.gripper),
            restart_server=self.restart,
            max_force_n=self.max_force,
            say=lambda _: None,
            **options,
        )


def test_server_restarts_only_after_the_link_and_the_gripper_are_ready():
    steps = Steps(gripper=FakeGripper(state(0.010), state(0.084)))
    assert steps.run() == 0
    assert steps.calls == ["link", "restart", "force"]
    assert steps.gripper.opened_to == [STROKE]


def test_missing_can_link_stops_before_anything_moves():
    steps = Steps(link_up=False, gripper=FakeGripper(state(0.010)))
    with pytest.raises(StartError, match="can0 is not up"):
        steps.run()
    assert steps.calls == ["link"]
    assert steps.gripper.opened_to == []


def test_gripper_failure_leaves_the_running_server_untouched():
    steps = Steps(gripper=FakeGripper(state(0.010, activated=False)))
    with pytest.raises(StartError):
        steps.run()
    assert "restart" not in steps.calls


def test_load_on_the_pads_after_the_start_is_reported_as_a_failure():
    steps = Steps(forces=0.40)
    assert steps.run(zero_tolerance_n=0.05) == 1


def test_start_without_a_gripper_must_be_asked_for_explicitly():
    steps = Steps()
    with pytest.raises(StartError, match="gripper"):
        steps.run(gripper=None)
    assert steps.run(gripper=None, no_gripper=True) == 0


STATUS_YAML = """header:
  stamp:
    sec: 1794746250
    nanosec: 222351139
  frame_id: ''
model: 2f85
connected: true
activated: true
moving: false
object_detected: false
fault_code: 0
fault_message: ''
width: 0.0097
stroke: 0.085
---
"""


OPENED = """Result:
    state:
      position: [0.085]
    stalled: false
    reached_goal: true

Goal finished with status: SUCCEEDED
"""


def completed(stdout="", returncode=0, stderr=""):
    return subprocess.CompletedProcess([], returncode, stdout, stderr)


def test_ros_gripper_reads_the_driver_status_topic():
    commands = []

    def run(command, **_):
        commands.append(command)
        return completed(STATUS_YAML)

    gripper = start.RosGripper(setup_files=("/opt/ros/jazzy/setup.bash",), run=run)
    assert gripper.state() == state(0.0097)
    script = commands[0][-1]
    assert "source /opt/ros/jazzy/setup.bash" in script
    assert "ros2 topic echo --once /robotiq_gripper/status" in script


def test_ros_gripper_opens_through_the_driver_action_and_reports_refusal():
    commands = []

    def run(command, **_):
        commands.append(command)
        return completed(OPENED)

    start.RosGripper(setup_files=(), run=run).open(0.085)
    script = commands[0][-1]
    assert "ros2 action send_goal /robotiq_gripper/gripper_cmd" in script
    assert "position: [0.085]" in script

    def refused(command, **_):
        return completed("Goal was rejected.")

    with pytest.raises(StartError, match="did not complete"):
        start.RosGripper(setup_files=(), run=refused).open(0.085)


def test_ros_gripper_names_a_driver_that_is_not_running():
    def run(command, **_):
        return completed(returncode=124)

    with pytest.raises(StartError, match="gripper driver"):
        start.RosGripper(setup_files=(), run=run).state()


def test_site_options_come_from_the_optional_start_table(tmp_path):
    config = tmp_path / "xela.toml"
    config.write_text(
        '[xela]\nhost = "127.0.0.1"\n\n[xela_start]\nserver = "bin/xela_server"\n'
        'ros_setup = ["/opt/ros/jazzy/setup.bash", "../ws/install/setup.bash"]\n'
        'gripper_node = "/left_gripper"\nzero_tolerance_n = 0.1\n'
    )
    options = start.StartOptions.from_toml(config)
    # Relative paths are relative to the file that names them.
    assert options.server == tmp_path / "bin" / "xela_server"
    assert options.ros_setup == (
        "/opt/ros/jazzy/setup.bash",
        str((tmp_path / ".." / "ws" / "install" / "setup.bash").resolve()),
    )
    assert options.gripper_node == "/left_gripper"
    assert options.zero_tolerance_n == 0.1


def test_start_table_is_optional_and_rejects_unknown_or_unsafe_values(tmp_path):
    config = tmp_path / "xela.toml"
    config.write_text('[xela]\nhost = "127.0.0.1"\n')
    assert start.StartOptions.from_toml(config) == start.StartOptions()
    config.write_text('[xela_start]\nserver_path = "x"\n')
    with pytest.raises(ValueError, match="server_path"):
        start.StartOptions.from_toml(config)
    config.write_text("[xela_start]\nzero_tolerance_n = -1\n")
    with pytest.raises(ValueError, match="zero_tolerance_n"):
        start.StartOptions.from_toml(config)


def test_start_command_stops_with_a_clear_error_when_the_link_is_down(monkeypatch, capsys):
    from robot_hardware.xela import cli

    monkeypatch.setattr(start, "can_link_is_up", lambda: False)
    monkeypatch.setattr(
        start, "restart_xela_server", lambda *a, **k: pytest.fail("server was touched")
    )
    assert cli.main(["start", "--host", "127.0.0.1", "--no-gripper"]) == 1
    assert "can0 is not up" in capsys.readouterr().err


def test_opening_that_stalls_on_an_obstruction_is_an_error():
    """The driver finishes a stalled motion as SUCCEEDED; only its result tells."""
    stalled = OPENED.replace("stalled: false", "stalled: true").replace(
        "reached_goal: true", "reached_goal: false"
    )
    with pytest.raises(StartError, match="did not complete"):
        start.RosGripper(setup_files=(), run=lambda *a, **k: completed(stalled)).open(0.085)


@pytest.mark.parametrize(
    ("changes", "message"),
    [
        ({"connected": False}, "not communicating"),
        ({"fault_code": 7}, "fault 7"),
        ({"activated": False}, "not activated"),
        ({"moving": True}, "moving"),
        ({"object_detected": True}, "obstruction"),
    ],
)
def test_width_alone_does_not_prove_the_gripper_opened(changes, message):
    gripper = FakeGripper(state(0.010), state(0.084, **changes))
    with pytest.raises(StartError, match=message):
        start.ensure_gripper_open(gripper, say=lambda _: None)


@pytest.mark.parametrize("stdout", ["", "---\n", "width: [unclosed\n", "just text\n"])
def test_unreadable_gripper_status_is_a_start_error(stdout):
    gripper = start.RosGripper(setup_files=(), run=lambda *a, **k: completed(stdout))
    with pytest.raises(StartError, match="gripper status"):
        gripper.state()


@pytest.mark.parametrize("node", ["robotiq", "/a b", "/a;reboot", "/a/", "/$(id)", ""])
def test_gripper_node_name_cannot_carry_shell_text(node):
    with pytest.raises(ValueError, match="gripper_node"):
        start.StartOptions(gripper_node=node)
    with pytest.raises(ValueError, match="gripper_node"):
        start.RosGripper(setup_files=(), node=node)


def test_tolerance_must_be_a_real_number():
    with pytest.raises(ValueError, match="zero_tolerance_n"):
        start.StartOptions(zero_tolerance_n=True)


def snapshot(force=0.01, calibrated=None):
    import numpy as np

    from robot_hardware.xela.stream import XelaSensorFrame, XelaStreamFrame

    values = tuple([force] * 72) if calibrated is None else calibrated
    pad = XelaSensorFrame(
        1, "uSPa46", 24, 1.0, np.full((4, 6, 3), 100, dtype=np.uint16), calibrated=values
    )
    return XelaStreamFrame(1, 1.0, "test", "routine", (pad,))


def serve(monkeypatch, *reads):
    """Make connected_stream yield a client that replays `reads` (frames or errors)."""
    from contextlib import contextmanager

    queue = list(reads)

    class Client:
        def read(self):
            item = queue.pop(0) if len(queue) > 1 else queue[0]
            if isinstance(item, Exception):
                raise item
            return item

    @contextmanager
    def connect(config):
        yield Client()

    monkeypatch.setattr(start, "connected_stream", connect)
    monkeypatch.setattr(start.time, "sleep", lambda _: None)


def test_zero_check_keeps_waiting_while_the_new_server_is_silent(monkeypatch):
    websocket = pytest.importorskip("websocket")
    from robot_hardware.xela.stream import XelaConfig, XelaSensorDropout

    serve(
        monkeypatch,
        websocket.WebSocketTimeoutException("idle"),
        websocket.WebSocketConnectionClosedException("closed"),
        XelaSensorDropout("sensor 1 dropped"),
        snapshot(0.03),
    )
    assert start.largest_force_after_start(XelaConfig(), settle_s=0.05) == pytest.approx(0.03)


def test_zero_check_always_measures_at_least_one_snapshot(monkeypatch):
    from robot_hardware.xela.stream import XelaConfig

    serve(monkeypatch, snapshot(0.40))
    assert start.largest_force_after_start(XelaConfig(), settle_s=0.0) == pytest.approx(0.40)


@pytest.mark.parametrize(
    "calibrated",
    [tuple([float("nan")] * 72), tuple([0.0] * 71 + [float("inf")]), tuple([0.0] * 9), None],
)
def test_zero_check_never_passes_on_forces_it_cannot_read(monkeypatch, calibrated):
    from dataclasses import replace

    from robot_hardware.xela.stream import XelaConfig

    frame = snapshot()
    frame = replace(frame, sensors=(replace(frame.sensors[0], calibrated=calibrated),))
    serve(monkeypatch, frame)
    with pytest.raises(StartError, match="zero cannot be checked"):
        start.largest_force_after_start(XelaConfig(), settle_s=0.0)


def test_missing_server_program_is_reported_before_anything_is_stopped(tmp_path, monkeypatch):
    monkeypatch.setattr(start, "_server_pids", lambda: pytest.fail("looked for a server to stop"))
    with pytest.raises(StartError, match="not found"):
        start.restart_xela_server(tmp_path / "xela_server")


def test_missing_viewer_is_found_before_the_hardware_is_touched(monkeypatch, capsys):
    import sys

    from robot_hardware.xela import cli

    monkeypatch.setitem(sys.modules, "robot_hardware.xela.plot", None)
    monkeypatch.setattr(start, "can_link_is_up", lambda: pytest.fail("hardware was touched"))
    assert cli.main(["start", "--host", "127.0.0.1", "--no-gripper", "--plot"]) == 1
    assert "viewer" in capsys.readouterr().err
