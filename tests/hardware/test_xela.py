"""Contracts for the read-only XELA WebSocket stream boundary."""

from __future__ import annotations

import json
import subprocess
import sys
from contextlib import contextmanager
from dataclasses import FrozenInstanceError
from pathlib import Path
from typing import Any

import numpy as np
import pytest

from robot_hardware.xela import (
    XelaClient,
    XelaConfig,
    XelaSensorDropout,
    XelaSensorExpect,
    cli,
    connected_stream,
    parse_stream_message,
)


def _xyz(taxels: int, offset: int = 0) -> list[int]:
    return [offset + i for i in range(taxels * 3)]


def _sensor_payload(
    index: int,
    *,
    model: str,
    taxels: int,
    offset: int = 0,
    extra: dict[str, object] | None = None,
) -> dict[str, object]:
    payload: dict[str, object] = {
        "time": 10.0 + index,
        "sensor": str(index),
        "model": model,
        "taxels": taxels,
        "integer": _xyz(taxels, offset),
    }
    if extra:
        payload.update(extra)
    return payload


def _stream_payload(*sensors: dict[str, object], **header: object) -> dict[str, object]:
    body: dict[str, object] = {
        "message": 49090,
        "time": 1708406349.5611684,
        "version": "1.8.0b_198105",
        "sensors": len(sensors),
        "type": "routine",
    }
    body.update(header)
    for sensor in sensors:
        body[str(sensor["sensor"])] = sensor
    return body


@pytest.mark.parametrize(
    "values",
    [
        {"host": ""},
        {"host": "   "},
        {"host": "127.0.0.1", "port": 0},
        {"host": "127.0.0.1", "port": 65536},
        {"host": "127.0.0.1", "port": True},
        {"host": "127.0.0.1", "timeout_s": 0.0},
        {"host": "127.0.0.1", "timeout_s": float("inf")},
        {
            "host": "127.0.0.1",
            "sensors": (XelaSensorExpect(index=1), XelaSensorExpect(index=1)),
        },
    ],
)
@pytest.mark.contract
def test_config_rejects_unsafe_stream_settings(values: dict[str, object]) -> None:
    """Invalid endpoints and sensor identities must fail before a socket opens."""
    with pytest.raises((TypeError, ValueError)):
        XelaConfig(**values)  # type: ignore[arg-type]


@pytest.mark.parametrize(
    "kwargs",
    [
        {"index": 0},
        {"index": 65},
        {"index": True},
        {"index": 1, "model": ""},
    ],
)
@pytest.mark.contract
def test_sensor_expect_rejects_unsafe_identity(kwargs: dict[str, object]) -> None:
    """Pad indices and models must be explicit before they are pinned in config."""
    with pytest.raises((TypeError, ValueError)):
        XelaSensorExpect(**kwargs)  # type: ignore[arg-type]


@pytest.mark.contract
def test_config_loads_the_xela_toml_table_and_is_frozen(tmp_path: Path) -> None:
    """The file boundary must map host, port, timeout and expected sensor rows."""
    path = tmp_path / "robot_hardware.toml"
    path.write_text(
        "[xela]\n"
        'host = "10.0.0.8"\n'
        "port = 5002\n"
        "timeout_s = 1.5\n"
        "[[xela.sensors]]\n"
        "index = 1\n"
        'model = "uSPa46"\n'
        "[[xela.sensors]]\n"
        "index = 3\n"
        'model = "uSPa44"\n'
    )

    config = XelaConfig.from_toml(path)

    assert config == XelaConfig(
        host="10.0.0.8",
        port=5002,
        timeout_s=1.5,
        sensors=(
            XelaSensorExpect(1, "uSPa46"),
            XelaSensorExpect(3, "uSPa44"),
        ),
    )
    with pytest.raises(FrozenInstanceError):
        config.host = "127.0.0.1"  # type: ignore[misc]


@pytest.mark.contract
def test_parse_keeps_every_sensor_in_one_snapshot() -> None:
    """One broadcast must return every pad, including extras beyond pinned ids."""
    payload = _stream_payload(
        _sensor_payload(1, model="XR1946", taxels=24, offset=0),
        _sensor_payload(2, model="uSPa46", taxels=24, offset=1000),
        _sensor_payload(
            3,
            model="XR1944",
            taxels=16,
            offset=2000,
            extra={"temp": [300.1], "ups": [80.0], "calibrated": [0.1, 0.2, 0.3]},
        ),
    )
    config = XelaConfig(sensors=(XelaSensorExpect(1, "uSPa46"), XelaSensorExpect(2)))

    frame = parse_stream_message(json.dumps(payload), config)

    assert frame.sequence == 49090
    assert frame.time == 1708406349.5611684
    assert frame.version == "1.8.0b_198105"
    assert frame.type == "routine"
    assert [sensor.index for sensor in frame.sensors] == [1, 2, 3]
    assert frame.sensors[0].xyz.shape == (4, 6, 3)
    assert frame.sensors[0].xyz.dtype == np.uint16
    assert int(frame.sensors[0].xyz[0, 0, 0]) == 0
    assert int(frame.sensors[1].xyz[0, 0, 0]) == 1000
    assert frame.sensors[2].xyz.shape == (4, 4, 3)
    assert frame.sensors[2].temp == (300.1,)
    assert frame.sensors[2].ups == (80.0,)
    assert frame.sensors[2].calibrated == (0.1, 0.2, 0.3)


@pytest.mark.contract
def test_parse_reports_a_silent_sensor_as_a_dropout() -> None:
    """xela_server keeps broadcasting zero counts and null forces when a pad stops sending."""
    silent = _sensor_payload(
        2, model="uSPa46", taxels=24, extra={"integer": [0] * 72, "calibrated": [None] * 72}
    )
    payload = _stream_payload(_sensor_payload(1, model="uSPa46", taxels=24, offset=100), silent)
    with pytest.raises(XelaSensorDropout, match="sensor 2 dropped") as caught:
        parse_stream_message(json.dumps(payload), XelaConfig())
    # Callers that only know the documented malformed-input error still see it.
    assert isinstance(caught.value, ValueError)


def test_parse_reports_null_forces_as_a_dropout_even_with_counts_left() -> None:
    """Seen on the hardware: forces go null one packet before the counts reach zero."""
    fading = _sensor_payload(
        1, model="uSPa46", taxels=24, offset=100, extra={"calibrated": [None] * 72}
    )
    with pytest.raises(XelaSensorDropout, match="sensor 1 dropped"):
        parse_stream_message(json.dumps(_stream_payload(fading)), XelaConfig())


def test_parse_rejects_a_missing_expected_sensor() -> None:
    """Pinned indices must be present in the snapshot."""
    payload = _stream_payload(_sensor_payload(1, model="uSPa46", taxels=24))
    config = XelaConfig(sensors=(XelaSensorExpect(1), XelaSensorExpect(2)))

    with pytest.raises(ValueError, match="sensor 2"):
        parse_stream_message(json.dumps(payload), config)


@pytest.mark.contract
def test_parse_rejects_model_family_mismatch() -> None:
    """An expected model family must match the reported sensor identity."""
    payload = _stream_payload(_sensor_payload(1, model="uSPa44", taxels=16))
    config = XelaConfig(sensors=(XelaSensorExpect(1, "uSPa46"),))

    with pytest.raises(ValueError, match="uSPa46"):
        parse_stream_message(json.dumps(payload), config)


class FakeWebSocket:
    """Replay JSON text and record close without opening a network socket."""

    def __init__(self, messages: list[str]) -> None:
        self.messages = list(messages)
        self.closed = False
        self.url: str | None = None
        self.timeout: object = None

    def recv(self) -> str:
        if not self.messages:
            raise TimeoutError("no further stream messages")
        return self.messages.pop(0)

    def close(self) -> None:
        self.closed = True

    def abort(self) -> None:
        self.closed = True


def _install_fake_transport(monkeypatch: pytest.MonkeyPatch, messages: list[str]) -> FakeWebSocket:
    socket = FakeWebSocket(messages)

    def create_connection(url: str, **kwargs: object) -> FakeWebSocket:
        socket.url = url
        socket.timeout = kwargs.get("timeout")
        return socket

    module = type(sys)("websocket")
    module.create_connection = create_connection  # type: ignore[attr-defined]
    monkeypatch.setitem(sys.modules, "websocket", module)
    return socket


def _welcome_and_two_pads() -> list[str]:
    welcome = json.dumps({"message": "Welcome", "type": "welcome", "sensors": 2})
    data = json.dumps(
        _stream_payload(
            _sensor_payload(1, model="uSPa46", taxels=24),
            _sensor_payload(2, model="XR1946", taxels=24, offset=50),
        )
    )
    return [welcome, data]


@pytest.mark.contract
def test_connected_stream_skips_welcome_and_closes(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Construction must skip the welcome packet and own the socket close."""
    socket = _install_fake_transport(monkeypatch, _welcome_and_two_pads())
    config = XelaConfig(host="127.0.0.1", port=5000, timeout_s=1.0)

    with connected_stream(config) as client:
        assert isinstance(client, XelaClient)
        frame = client.read()

    assert socket.url == "ws://127.0.0.1:5000"
    assert socket.timeout == 1.0
    assert socket.closed
    assert [sensor.index for sensor in frame.sensors] == [1, 2]


@pytest.mark.contract
def test_connected_stream_closes_after_caller_error(monkeypatch: pytest.MonkeyPatch) -> None:
    """Caller failures must not leak a successfully opened WebSocket."""
    socket = _install_fake_transport(monkeypatch, _welcome_and_two_pads())

    with pytest.raises(RuntimeError, match="caller failed"), connected_stream(XelaConfig()):
        raise RuntimeError("caller failed")

    assert socket.closed


@pytest.mark.contract
def test_hardware_import_does_not_require_websocket() -> None:
    """Configuration and CLI discovery must remain usable before the extra is installed."""
    script = (
        "import sys; import robot_hardware; import robot_hardware.xela; import robot_hardware.xela.cli; "
        "assert 'websocket' not in sys.modules"
    )
    subprocess.run([sys.executable, "-c", script], check=True)


@pytest.mark.contract
def test_status_cli_emits_json_native_multi_sensor_snapshot(
    monkeypatch: pytest.MonkeyPatch, capsys: Any
) -> None:
    """Status must skip welcome, serialize both pads as JSON numbers, then disconnect."""
    socket = _install_fake_transport(monkeypatch, _welcome_and_two_pads())

    assert cli.main(["status", "--host", "127.0.0.1"]) == 0
    result = json.loads(capsys.readouterr().out)
    assert result["sequence"] == 49090
    assert [sensor["index"] for sensor in result["sensors"]] == [1, 2]
    assert result["sensors"][0]["xyz"][0][0] == [0, 1, 2]
    assert result["sensors"][1]["xyz"][0][0] == [50, 51, 52]
    assert socket.closed


class FakeStreamClient:
    """Yield a fixed number of parsed snapshots, then raise KeyboardInterrupt."""

    def __init__(self, payloads: list[dict[str, object]]) -> None:
        self._payloads = payloads
        self.closed = False

    def read(self) -> object:
        if not self._payloads:
            raise KeyboardInterrupt
        return parse_stream_message(json.dumps(self._payloads.pop(0)), XelaConfig())

    def close(self) -> None:
        self.closed = True


@pytest.mark.contract
def test_stream_cli_prints_each_snapshot_until_interrupt(
    monkeypatch: pytest.MonkeyPatch, capsys: Any
) -> None:
    """Stream must emit one JSON object per data message and exit cleanly on SIGINT."""
    client = FakeStreamClient(
        [
            _stream_payload(_sensor_payload(1, model="uSPa46", taxels=24), **{"message": 1}),
            _stream_payload(_sensor_payload(1, model="uSPa46", taxels=24), **{"message": 2}),
        ]
    )

    @contextmanager
    def fake_connected(config: XelaConfig):
        assert config.host == "10.1.2.3"
        assert config.port == 5001
        try:
            yield client
        finally:
            client.close()

    monkeypatch.setattr(cli, "connected_stream", fake_connected)

    assert cli.main(["stream", "--host", "10.1.2.3", "--port", "5001"]) == 0
    lines = [line for line in capsys.readouterr().out.splitlines() if line]
    assert [json.loads(line)["sequence"] for line in lines] == [1, 2]
    assert client.closed


@pytest.mark.contract
def test_status_cli_reports_transport_error(
    monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    """Connection failures must remain visible and return a failing exit code."""

    @contextmanager
    def boom(_config: XelaConfig):
        raise ConnectionRefusedError("xela_server is not listening")
        yield  # pragma: no cover

    monkeypatch.setattr(cli, "connected_stream", boom)

    assert cli.main(["status", "--host", "127.0.0.1"]) == 1
    captured = capsys.readouterr()
    assert captured.out == ""
    assert "ConnectionRefusedError:" in captured.err
    assert "xela_server is not listening" in captured.err


@pytest.mark.contract
def test_pinned_websocket_constructs_over_create_connection(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """The pinned websocket-client library must be the actual connection boundary."""
    websocket = pytest.importorskip("websocket")
    socket = FakeWebSocket(_welcome_and_two_pads())
    monkeypatch.setattr(
        websocket,
        "create_connection",
        lambda url, **kwargs: socket,
    )

    with connected_stream(XelaConfig()) as client:
        frame = client.read()

    assert socket.closed
    assert len(frame.sensors) == 2
