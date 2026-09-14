"""Contracts for the read-only Robotiq USB boundary."""

from __future__ import annotations

import json
import subprocess
import sys
from contextlib import contextmanager
from dataclasses import FrozenInstanceError
from pathlib import Path
from types import ModuleType
from typing import Any

import numpy as np
import pytest

from robot_hardware.robotiq import RobotiqConfig, cli, connected_gripper


@pytest.mark.parametrize(
    "values",
    [
        {"port": ""},
        {"port": "auto"},
        {"port": "/dev/ttyUSB0", "device_id": True},
        {"port": "/dev/ttyUSB0", "device_id": 0},
        {"port": "/dev/ttyUSB0", "device_id": 248},
        {"port": "/dev/ttyUSB0", "baudrate": False},
        {"port": "/dev/ttyUSB0", "baudrate": 0},
    ],
)
@pytest.mark.contract
def test_config_rejects_unsafe_serial_settings(values: dict[str, object]) -> None:
    """Invalid endpoints and Modbus values must fail before SDK construction."""
    with pytest.raises((TypeError, ValueError)):
        RobotiqConfig(**values)  # type: ignore[arg-type]


@pytest.mark.contract
def test_config_loads_the_robotiq_toml_table_and_is_frozen(tmp_path: Path) -> None:
    """The file boundary must map only explicit Robotiq serial settings."""
    path = tmp_path / "robot_hardware.toml"
    path.write_text(
        '[robotiq]\nport = "/dev/serial/by-id/gripper"\ndevice_id = 17\nbaudrate = 57600\n'
    )

    config = RobotiqConfig.from_toml(path)

    assert config == RobotiqConfig("/dev/serial/by-id/gripper", 17, 57600)
    with pytest.raises(FrozenInstanceError):
        config.port = "/dev/ttyUSB0"  # type: ignore[misc]


class FakeGripper:
    """Record the public SDK lifecycle while accepting its constructor contract."""

    instances: list[FakeGripper] = []

    def __init__(self, **kwargs: object) -> None:
        self.kwargs = kwargs
        self.disconnected = False
        self.instances.append(self)

    def disconnect(self) -> None:
        self.disconnected = True


def install_fake_sdk(monkeypatch: pytest.MonkeyPatch) -> None:
    """Expose a minimal public SDK module at the external import boundary."""
    FakeGripper.instances.clear()
    module = ModuleType("pyrobotiqgripper")
    module.RobotiqGripper = FakeGripper  # type: ignore[attr-defined]
    monkeypatch.setitem(sys.modules, "pyrobotiqgripper", module)


@pytest.mark.contract
def test_connected_gripper_maps_config_and_disconnects(monkeypatch: pytest.MonkeyPatch) -> None:
    """A successful context must own exactly the constructed SDK connection."""
    install_fake_sdk(monkeypatch)
    config = RobotiqConfig("/dev/ttyUSB7", device_id=23, baudrate=57600)

    with connected_gripper(config) as gripper:
        assert gripper is FakeGripper.instances[0]

    instance = FakeGripper.instances[0]
    assert instance.kwargs == {
        "com_port": "/dev/ttyUSB7",
        "device_id": 23,
        "baudrate": 57600,
        "connection_type": "RTU",
    }
    assert instance.disconnected


@pytest.mark.contract
def test_connected_gripper_disconnects_after_caller_error(monkeypatch: pytest.MonkeyPatch) -> None:
    """Caller failures must not leak a successfully constructed serial connection."""
    install_fake_sdk(monkeypatch)

    with (
        pytest.raises(RuntimeError, match="caller failed"),
        connected_gripper(RobotiqConfig("/dev/ttyUSB7")),
    ):
        raise RuntimeError("caller failed")

    assert FakeGripper.instances[0].disconnected


@pytest.mark.contract
def test_hardware_import_does_not_require_the_sdk() -> None:
    """Configuration and CLI discovery must remain usable before SDK installation."""
    script = (
        "import sys; import robot_hardware; import robot_hardware.robotiq.cli; "
        "assert 'pyrobotiqgripper' not in sys.modules"
    )
    subprocess.run([sys.executable, "-c", script], check=True)


@pytest.mark.contract
def test_status_cli_emits_json_native_snapshot(
    monkeypatch: pytest.MonkeyPatch, capsys: Any
) -> None:
    """Status must refresh once and serialize SDK NumPy scalars as JSON numbers."""

    class StatusGripper:
        refresh: bool | None = None

        def status(self, *, refreshStatus: bool) -> dict[str, object]:
            self.refresh = refreshStatus
            return {"time": np.float64(12.25), "gACT": np.int64(1), "gPO": np.uint8(42)}

    gripper = StatusGripper()

    @contextmanager
    def fake_connected(config: RobotiqConfig):
        assert config == RobotiqConfig("/dev/ttyUSB2")
        yield gripper

    monkeypatch.setattr(cli, "connected_gripper", fake_connected)

    assert cli.main(["status", "--port", "/dev/ttyUSB2"]) == 0
    assert json.loads(capsys.readouterr().out) == {"time": 12.25, "gACT": 1, "gPO": 42}
    assert gripper.refresh is True


@pytest.mark.contract
def test_ports_cli_lists_metadata_without_opening_devices(
    monkeypatch: pytest.MonkeyPatch, capsys: Any
) -> None:
    """Port discovery must report operating-system metadata without probing transport."""
    from serial.tools import list_ports
    from serial.tools.list_ports_common import ListPortInfo

    port = ListPortInfo("/dev/ttyUSB4")
    port.description = "USB-RS485 Cable"
    port.hwid = "USB VID:PID=0403:6015"
    port.vid = 0x0403
    port.pid = 0x6015
    port.serial_number = "ABC123"
    monkeypatch.setattr(list_ports, "comports", lambda: [port])

    assert cli.main(["ports"]) == 0
    assert json.loads(capsys.readouterr().out) == [
        {
            "device": "/dev/ttyUSB4",
            "description": "USB-RS485 Cable",
            "hwid": "USB VID:PID=0403:6015",
            "manufacturer": None,
            "product": None,
            "serial_number": "ABC123",
            "vid": 1027,
            "pid": 24597,
            "location": None,
            "interface": None,
        }
    ]


class FakeResponse:
    """Mirror the SDK fields returned by a successful Modbus register read."""

    def __init__(self, registers: list[int]) -> None:
        self.registers = registers


class FakeModbusClient:
    """Provide the external transport while rejecting any unplanned SDK writes."""

    instances: list[FakeModbusClient] = []
    responses: list[object] = [FakeResponse([0x3100, 0x002A, 0x2B05])]

    def __init__(self, **kwargs: object) -> None:
        self.kwargs = kwargs
        self.closed = False
        self.read_count = 0
        self.instances.append(self)

    def connect(self) -> bool:
        return True

    def close(self) -> None:
        self.closed = True

    def read_input_registers(self, address: int, *, count: int, device_id: int) -> object:
        assert (address, count, device_id) == (2000, 3, 9)
        response = self.responses[min(self.read_count, len(self.responses) - 1)]
        self.read_count += 1
        return response


def patch_real_sdk_transport(monkeypatch: pytest.MonkeyPatch) -> ModuleType:
    """Patch only the actual SDK's physical Modbus boundary."""
    sdk = pytest.importorskip("pyrobotiqgripper")
    sdk_module = pytest.importorskip("pyrobotiqgripper.gripper")
    FakeModbusClient.instances.clear()
    monkeypatch.setattr(sdk_module, "ModbusSerialClient", FakeModbusClient)
    return sdk


@pytest.mark.contract
def test_pinned_sdk_constructs_reads_status_and_disconnects_without_writes(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """The pinned SDK must support the complete read-only lifecycle over fake Modbus."""
    patch_real_sdk_transport(monkeypatch)
    FakeModbusClient.responses = [FakeResponse([0x3100, 0x002A, 0x2B05])]

    with connected_gripper(RobotiqConfig("/dev/ttyUSB9")) as gripper:
        snapshot = gripper.status(refreshStatus=True)

    client = FakeModbusClient.instances[0]
    assert client.kwargs["port"] == "/dev/ttyUSB9"
    assert client.read_count == 2
    assert client.closed
    assert {key: int(value) for key, value in snapshot.items() if key != "time"} == {
        "gOBJ": 0,
        "gSTA": 3,
        "gGTO": 0,
        "gACT": 1,
        "kFLT": 0,
        "gFLT": 0,
        "gPR": 42,
        "gPO": 43,
        "gCU": 5,
    }


@pytest.mark.contract
def test_pinned_sdk_propagates_fault_and_malformed_read_failures(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """The boundary must expose the pinned SDK's fault and malformed-response errors."""
    sdk = patch_real_sdk_transport(monkeypatch)
    FakeModbusClient.responses = [FakeResponse([0, 7 << 8, 0])]
    with pytest.raises(sdk.GripperFaultError), connected_gripper(RobotiqConfig("/dev/ttyUSB9")):
        pass

    class MissingRegisters:
        pass

    FakeModbusClient.responses = [MissingRegisters()]
    with (
        pytest.raises(AttributeError, match="registers"),
        connected_gripper(RobotiqConfig("/dev/ttyUSB9")),
    ):
        pass


@pytest.mark.contract
def test_status_cli_reports_sdk_error_and_disconnects(
    monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    """Malformed SDK responses must remain visible and return a failing exit code."""
    patch_real_sdk_transport(monkeypatch)
    FakeModbusClient.responses = [FakeResponse([0x3100, 0, 0]), object()]

    assert cli.main(["status", "--port", "/dev/ttyUSB9"]) == 1
    captured = capsys.readouterr()
    assert captured.out == ""
    assert "AttributeError:" in captured.err and "registers" in captured.err
    assert FakeModbusClient.instances[0].closed
