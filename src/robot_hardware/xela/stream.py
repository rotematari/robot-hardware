"""Configure and read a multi-sensor XELA stream from xela_server."""

from __future__ import annotations

import json
import math
import tomllib
from collections.abc import Iterator, Mapping
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Protocol

import numpy as np

_MAX_SENSORS = 64
_LAYOUT_BY_TAXELS = {1: (1, 1), 2: (2, 1), 4: (2, 2), 16: (4, 4), 24: (4, 6)}
_MODEL_FAMILY = {
    "uspa46": "uSPa46",
    "xr1946": "uSPa46",
    "uspa44": "uSPa44",
    "xr1944": "uSPa44",
    "xr2144": "uSPa44",
    "xr2244": "uSPa44",
    "xr1844": "uSPa44",
    "uspa22": "uSPa22",
    "xr1922": "uSPa22",
    "uspa21": "uSPa21",
    "xr1921": "uSPa21",
    "uspa11": "uSPa11",
    "xr1911": "uSPa11",
}
_FAMILY_LAYOUT = {
    "uSPa46": (4, 6),
    "uSPa44": (4, 4),
    "uSPa22": (2, 2),
    "uSPa21": (2, 1),
    "uSPa11": (1, 1),
}


class _WebSocket(Protocol):
    def recv(self) -> str | bytes: ...

    def close(self) -> None: ...

    def abort(self) -> None: ...


@dataclass(frozen=True)
class XelaSensorExpect:
    """Identify one pad that must appear in each data snapshot."""

    index: int
    model: str | None = None

    def __post_init__(self) -> None:
        if type(self.index) is not int or not 1 <= self.index <= _MAX_SENSORS:
            raise ValueError("sensor index must be an integer from 1 to 64")
        if self.model is not None and (not isinstance(self.model, str) or not self.model.strip()):
            raise ValueError("sensor model must be a nonempty string when provided")


@dataclass(frozen=True)
class XelaConfig:
    """Select the xela_server WebSocket and optional expected pads."""

    host: str = "127.0.0.1"
    port: int = 5000
    timeout_s: float = 1.0
    sensors: tuple[XelaSensorExpect, ...] = ()

    def __post_init__(self) -> None:
        if not isinstance(self.host, str) or not self.host.strip():
            raise ValueError("host must be an explicit nonempty hostname or address")
        if type(self.port) is not int or not 1 <= self.port <= 65535:
            raise ValueError("port must be an integer from 1 to 65535")
        if type(self.timeout_s) is bool or not isinstance(self.timeout_s, (int, float)):
            raise ValueError("timeout_s must be a positive finite number")
        if not math.isfinite(self.timeout_s) or self.timeout_s <= 0:
            raise ValueError("timeout_s must be a positive finite number")
        if type(self.sensors) is not tuple:
            raise ValueError("sensors must be a tuple of XelaSensorExpect values")
        seen: set[int] = set()
        for sensor in self.sensors:
            if not isinstance(sensor, XelaSensorExpect):
                raise ValueError("sensors must be a tuple of XelaSensorExpect values")
            if sensor.index in seen:
                raise ValueError(f"duplicate sensor index {sensor.index}")
            seen.add(sensor.index)
        object.__setattr__(self, "timeout_s", float(self.timeout_s))

    @classmethod
    def from_toml(cls, path: str | Path) -> XelaConfig:
        """Load explicit settings from a TOML file's xela table."""
        with Path(path).open("rb") as stream:
            data = tomllib.load(stream)
        table = data.get("xela")
        if not isinstance(table, dict):
            raise ValueError("configuration requires an [xela] table")
        values = dict(table)
        raw_sensors = values.pop("sensors", [])
        if raw_sensors is None:
            raw_sensors = []
        if not isinstance(raw_sensors, list):
            raise ValueError("xela.sensors must be an array of tables")
        sensors = tuple(XelaSensorExpect(**row) for row in raw_sensors)
        return cls(sensors=sensors, **values)


class XelaSensorDropout(ValueError):
    """xela_server is reachable but reports no data from a configured pad."""


@dataclass(frozen=True)
class XelaSensorFrame:
    """One pad inside a synchronized stream snapshot."""

    index: int
    model: str
    taxels: int
    time: float
    xyz: np.ndarray
    calibrated: tuple[float, ...] | None = None
    temp: tuple[float, ...] | None = None
    ups: tuple[float, ...] | None = None


@dataclass(frozen=True)
class XelaStreamFrame:
    """One xela_server broadcast containing every reported pad."""

    sequence: int
    time: float
    version: str
    type: str
    sensors: tuple[XelaSensorFrame, ...]


def _family_for(model: str) -> str | None:
    return _MODEL_FAMILY.get(model.strip().lower())


def _layout_for(model: str, taxels: int) -> tuple[int, int]:
    family = _family_for(model)
    if family is not None:
        rows, cols = _FAMILY_LAYOUT[family]
        if rows * cols != taxels:
            raise ValueError(f"{model} reports {taxels} taxels, expected {rows * cols}")
        return rows, cols
    if taxels not in _LAYOUT_BY_TAXELS:
        raise ValueError(f"cannot infer layout for model {model!r} with {taxels} taxels")
    return _LAYOUT_BY_TAXELS[taxels]


def _optional_floats(value: object, name: str) -> tuple[float, ...] | None:
    if value is None:
        return None
    if not isinstance(value, list) or not all(isinstance(item, (int, float)) for item in value):
        raise ValueError(f"{name} must be a list of numbers")
    return tuple(float(item) for item in value)


def _parse_sensor(
    index: int, payload: Mapping[str, Any], expected: XelaSensorExpect | None
) -> XelaSensorFrame:
    reported = payload.get("sensor")
    if reported is not None and str(reported) != str(index):
        raise ValueError(f"sensor {index} reports identity {reported!r}")
    model = payload.get("model")
    if not isinstance(model, str) or not model.strip():
        raise ValueError(f"sensor {index} is missing a model")
    if expected is not None and expected.model is not None:
        expected_family = _family_for(expected.model) or expected.model.strip().lower()
        actual_family = _family_for(model) or model.strip().lower()
        if actual_family != expected_family:
            raise ValueError(f"sensor {index} model {model!r} does not match {expected.model}")
    taxels = payload.get("taxels")
    if type(taxels) is not int or taxels <= 0:
        raise ValueError(f"sensor {index} taxels must be a positive integer")
    values = payload.get("integer")
    if not isinstance(values, list) or len(values) != taxels * 3:
        raise ValueError(f"sensor {index} integer must contain {taxels * 3} values")
    if any(type(item) is not int or not 0 <= item <= 65535 for item in values):
        raise ValueError(f"sensor {index} integer values must be unsigned 16-bit")
    forces = payload.get("calibrated")
    if not any(values) or (isinstance(forces, list) and any(item is None for item in forces)):
        # A working taxel never reads zero on every axis. xela_server keeps
        # broadcasting when a pad stops sending: first with null forces, then
        # with zero counts as well.
        raise XelaSensorDropout(f"sensor {index} dropped: xela_server reports no data from it")
    rows, cols = _layout_for(model, taxels)
    xyz = np.asarray(values, dtype=np.uint16).reshape(rows, cols, 3)
    time = payload.get("time", 0.0)
    if not isinstance(time, (int, float)) or type(time) is bool:
        raise ValueError(f"sensor {index} time must be a number")
    return XelaSensorFrame(
        index=index,
        model=model,
        taxels=taxels,
        time=float(time),
        xyz=xyz,
        calibrated=_optional_floats(payload.get("calibrated"), "calibrated"),
        temp=_optional_floats(payload.get("temp"), "temp"),
        ups=_optional_floats(payload.get("ups"), "ups"),
    )


def _is_welcome(payload: Mapping[str, Any]) -> bool:
    return payload.get("type") == "welcome" or payload.get("message") == "Welcome"


def parse_stream_message(raw: str, config: XelaConfig) -> XelaStreamFrame:
    """Parse one xela_server JSON broadcast into an ordered multi-pad snapshot."""
    try:
        payload = json.loads(raw)
    except json.JSONDecodeError as exc:
        raise ValueError("stream message is not valid JSON") from exc
    if not isinstance(payload, dict):
        raise ValueError("stream message must be a JSON object")
    return _parse_payload(payload, config)


def _parse_payload(payload: Mapping[str, Any], config: XelaConfig) -> XelaStreamFrame:
    """Validate a decoded packet, shared by direct parsing and the live reader."""
    if _is_welcome(payload):
        raise ValueError("welcome messages have no taxel snapshot")
    sensors: list[XelaSensorFrame] = []
    expected = {item.index: item for item in config.sensors}
    for key, value in payload.items():
        if not key.isdigit():
            continue
        index = int(key)
        if not 1 <= index <= _MAX_SENSORS:
            raise ValueError(f"sensor index {index} is outside 1..64")
        if not isinstance(value, dict):
            raise ValueError(f"sensor {index} payload must be an object")
        sensors.append(_parse_sensor(index, value, expected.get(index)))
    sensors.sort(key=lambda item: item.index)
    present = {item.index for item in sensors}
    missing = [index for index in expected if index not in present]
    if missing:
        raise ValueError(f"sensor {missing[0]} is missing from the stream snapshot")
    if not sensors:
        raise ValueError("stream snapshot contains no sensors")
    declared = payload.get("sensors")
    if type(declared) is int and declared != len(sensors):
        raise ValueError(
            f"server reports {declared} sensors but the message contains {len(sensors)}"
        )
    sequence = payload.get("message")
    if type(sequence) is not int:
        raise ValueError("data snapshots require an integer sequence")
    time = payload.get("time", 0.0)
    if not isinstance(time, (int, float)) or type(time) is bool:
        raise ValueError("snapshot time must be a number")
    version = payload.get("version", "")
    if not isinstance(version, str):
        raise ValueError("snapshot version must be a string")
    kind = payload.get("type", "routine")
    if not isinstance(kind, str):
        raise ValueError("snapshot type must be a string")
    return XelaStreamFrame(
        sequence=sequence,
        time=float(time),
        version=version,
        type=kind,
        sensors=tuple(sensors),
    )


def stream_frame_json(frame: XelaStreamFrame) -> dict[str, object]:
    """Convert a snapshot to JSON-native lists and numbers."""
    return {
        "sequence": frame.sequence,
        "time": float(frame.time),
        "version": frame.version,
        "type": frame.type,
        "sensors": [
            {
                "index": sensor.index,
                "model": sensor.model,
                "taxels": sensor.taxels,
                "time": float(sensor.time),
                "xyz": sensor.xyz.tolist(),
                "calibrated": None if sensor.calibrated is None else list(sensor.calibrated),
                "temp": None if sensor.temp is None else list(sensor.temp),
                "ups": None if sensor.ups is None else list(sensor.ups),
            }
            for sensor in frame.sensors
        ],
    }


class XelaClient:
    """Read synchronized multi-pad snapshots from an open WebSocket."""

    def __init__(self, socket: _WebSocket, config: XelaConfig) -> None:
        self._socket = socket
        self._config = config

    def interrupt(self) -> None:
        """Wake a blocked reader during shutdown; the connection context owns close."""
        self._socket.abort()

    def read(self) -> XelaStreamFrame:
        """Return the next taxel snapshot, skipping the server welcome packet."""
        while True:
            raw = self._socket.recv()
            if isinstance(raw, bytes):
                raw = raw.decode("utf-8")
            payload = json.loads(raw)
            if not isinstance(payload, dict):
                raise ValueError("stream message must be a JSON object")
            if _is_welcome(payload):
                continue
            return _parse_payload(payload, self._config)


def _open_websocket(config: XelaConfig) -> _WebSocket:
    try:
        import websocket
    except ModuleNotFoundError as exc:
        raise ModuleNotFoundError(
            "Install the hardware extra with `uv sync --extra xela` "
            "or use the standalone environment in docs/hardware-setup.md"
        ) from exc
    return websocket.create_connection(
        f"ws://{config.host}:{config.port}",
        timeout=config.timeout_s,
    )


@contextmanager
def connected_stream(config: XelaConfig) -> Iterator[XelaClient]:
    """Yield a stream client and close the WebSocket on context exit.

    Construction opens the configured endpoint and does not start xela_server
    or alter CAN. The caller reads snapshots through the yielded client.
    """
    socket = _open_websocket(config)
    try:
        yield XelaClient(socket, config)
    finally:
        socket.close()
