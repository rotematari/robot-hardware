"""Configure and read a Bota Systems Gen 0 EtherCAT force/torque sensor with Bota's driver.

Uses Bota's own `bota-driver` package (PyPI, published by Bota Systems). The Gen 0
EtherCAT interface is polled: the driver keeps the latest frame and repeats it between
sensor updates, and the sensor sends no timestamp or sample counter (Gen 0 user manual,
PDO 0x6000). A new sample is therefore a frame whose wrench differs from the previous
one, and each sample is stamped with this host's clocks when it is first seen.
"""

from __future__ import annotations

import json
import logging
import math
import re
import struct
import tempfile
import threading
import time
import tomllib
from collections.abc import Callable, Iterator
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Protocol

import numpy as np

_log = logging.getLogger(__name__)
MAX_POLL_SLEEP_US = 10_000.0  # also the longest delay before a stop request is seen
SERIAL_PATTERN = re.compile(r"(?:SN)?(\d+)")

COMMUNICATION_INTERFACE = "CANopen_over_EtherCAT_gen0"
RAW_SOCKET_HINT = (
    "EtherCAT needs raw-socket rights: run with the venv's Python copy that has "
    "cap_net_raw (see docs/hardware-setup.md, 'Bota SensONE')"
)


class _Frame(Protocol):
    force: Any
    torque: Any
    acceleration: Any
    angular_rate: Any
    temperature: float
    timestamp: int
    status: Any


class _Driver(Protocol):
    def configure(self) -> bool: ...

    def activate(self) -> bool: ...

    def deactivate(self) -> bool: ...

    def shutdown(self) -> bool: ...

    def read_frame(self) -> _Frame: ...


@dataclass(frozen=True)
class BotaConfig:
    """Select the EtherCAT network interface and the sensor's filter for one session.

    `sinc_length` is set by the driver at every start and is not saved on the sensor
    (the sensor reloads its stored settings at each EtherCAT INIT). 51 gives about
    1000 Hz (Bota's Gen 0 getting-started guide).
    """

    interface: str
    sinc_length: int = 51
    product_name: str = "BFT-SENS-ECAT-M8"
    serial_number: str = "SN000174"
    poll_sleep_us: float = 50.0
    sample_timeout_s: float = 1.0

    def __post_init__(self) -> None:
        if not isinstance(self.interface, str) or not self.interface.strip():
            raise ValueError(
                "interface must name the EtherCAT network interface, e.g. enx0123456789ab"
            )
        if type(self.sinc_length) is not int or not 2 <= self.sinc_length <= 512:
            raise ValueError("sinc_length must be an integer from 2 to 512")
        if not isinstance(self.product_name, str) or not self.product_name.strip():
            raise ValueError("product_name must be a nonempty string")
        if not isinstance(self.serial_number, str) or not SERIAL_PATTERN.fullmatch(
            self.serial_number
        ):
            raise ValueError('serial_number must be the label serial, e.g. "SN000174" or "174"')
        for name in ("poll_sleep_us", "sample_timeout_s"):
            value = getattr(self, name)
            if type(value) is bool or not isinstance(value, (int, float)):
                raise ValueError(f"{name} must be a positive finite number")
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be a positive finite number")
            object.__setattr__(self, name, float(value))
        if self.poll_sleep_us > MAX_POLL_SLEEP_US:
            raise ValueError(f"poll_sleep_us must be at most {MAX_POLL_SLEEP_US:g}")

    @classmethod
    def from_toml(cls, path: str | Path) -> BotaConfig:
        """Load settings from a TOML file's [bota] table."""
        with Path(path).open("rb") as stream:
            data = tomllib.load(stream)
        table = data.get("bota")
        if not isinstance(table, dict):
            raise ValueError("configuration requires a [bota] table")
        return cls(**table)

    def driver_config(self) -> dict[str, Any]:
        """The JSON configuration Bota's driver reads (its `ethercat_gen0.json` example)."""
        return {
            "driver_config": {
                "product_name": self.product_name,
                "serial_number": self.serial_number,
                "communication_interface_name": COMMUNICATION_INTERFACE,
                "communication_interface_params": {"network_interface": self.interface},
                "sensor_operation_params": {"sinc_length": self.sinc_length},
                "driver_operation_params": {"transform_imu_to_wrench_frame": False},
            }
        }


@dataclass(frozen=True)
class BotaSample:
    """One sensor update, in the sensor frame.

    Force and torque are those applied to the tool side (N, Nm); acceleration (m/s^2)
    and angular rate (rad/s) are in the IMU frame, which has the same axes as the
    force/torque frame on our unit (checked 15 Nov 2026). `driver_timestamp_us` is the
    driver's own counter, not a device clock.
    """

    receive_unix_ns: int
    receive_monotonic_ns: int
    driver_timestamp_us: int
    force: tuple[float, float, float]
    torque: tuple[float, float, float]
    acceleration: tuple[float, float, float]
    angular_rate: tuple[float, float, float]
    temperature_c: float
    invalid: bool

    @property
    def wrench(self) -> np.ndarray:
        return np.array(self.force + self.torque, dtype=np.float64)


def _triple(values: Any, name: str) -> tuple[float, float, float]:
    out = tuple(float(v) for v in values)
    if len(out) != 3:
        raise ValueError(f"{name} must have 3 components, got {len(out)}")
    return out  # type: ignore[return-value]


def sample_json(sample: BotaSample) -> dict[str, object]:
    """A JSON-safe record of one sample (non-finite values become null)."""

    def clean(values: tuple[float, ...]) -> list[float | None]:
        return [v if math.isfinite(v) else None for v in values]

    return {
        "receive_unix_ns": sample.receive_unix_ns,
        "receive_monotonic_ns": sample.receive_monotonic_ns,
        "driver_timestamp_us": sample.driver_timestamp_us,
        "force_N": clean(sample.force),
        "torque_Nm": clean(sample.torque),
        "acceleration_mps2": clean(sample.acceleration),
        "angular_rate_radps": clean(sample.angular_rate),
        "temperature_C": sample.temperature_c if math.isfinite(sample.temperature_c) else None,
        "invalid": sample.invalid,
    }


class ReadCancelled(Exception):
    """`BotaClient.read` was stopped by its `stop` event."""


def _change_key(values: tuple[float, ...], invalid: bool) -> bytes:
    # Bit-exact comparison: a repeated NaN compares equal to itself here.
    return struct.pack(f"<{len(values)}d?", *values, invalid)


class BotaClient:
    """Poll the driver and return each observed change of the sensor output.

    A change is a new wrench or a new `invalid` flag. Two consecutive sensor updates
    with bit-identical values cannot be told apart from a repeated frame (the Gen 0 PDO
    has no counter), so such an update is returned once, not twice.
    """

    def __init__(
        self,
        driver: _Driver,
        config: BotaConfig,
        *,
        sleep: Callable[[float], None] = time.sleep,
        monotonic: Callable[[], float] = time.monotonic,
    ) -> None:
        self._driver = driver
        self._config = config
        self._sleep = sleep
        self._monotonic = monotonic
        self._last: bytes | None = None
        self.polls = 0

    def read(self, stop: threading.Event | None = None) -> BotaSample:
        """Block until the output changes.

        Raises TimeoutError when a poll made after `sample_timeout_s` still shows no
        change; a change seen by that last poll is returned, since it is a real sample
        (the timeout detects a stalled sensor, not a late reader). Raises ReadCancelled
        when `stop` is set, checked before every poll, so within one poll sleep
        (at most `MAX_POLL_SLEEP_US`).
        """
        deadline = self._monotonic() + self._config.sample_timeout_s
        while True:
            if stop is not None and stop.is_set():
                raise ReadCancelled("read stopped")
            frame = self._driver.read_frame()
            self.polls += 1
            wrench = _triple(frame.force, "force") + _triple(frame.torque, "torque")
            invalid = bool(getattr(frame.status, "invalid", False))
            key = _change_key(wrench, invalid)
            if key != self._last:
                self._last = key
                return BotaSample(
                    receive_unix_ns=time.time_ns(),
                    receive_monotonic_ns=time.monotonic_ns(),
                    driver_timestamp_us=int(frame.timestamp),
                    force=wrench[:3],  # type: ignore[arg-type]
                    torque=wrench[3:],  # type: ignore[arg-type]
                    acceleration=_triple(frame.acceleration, "acceleration"),
                    angular_rate=_triple(frame.angular_rate, "angular_rate"),
                    temperature_c=float(frame.temperature),
                    invalid=invalid,
                )
            remaining = deadline - self._monotonic()
            if remaining <= 0:
                raise TimeoutError(f"no new sensor sample for {self._config.sample_timeout_s:g} s")
            self._sleep(min(self._config.poll_sleep_us * 1e-6, remaining))


def _bota_driver(config: BotaConfig) -> _Driver:
    import bota_driver  # Bota's package; installed with the `bota` extra.

    with tempfile.NamedTemporaryFile("w", suffix=".json", delete=False) as handle:
        json.dump(config.driver_config(), handle)
        path = handle.name
    try:
        return bota_driver.BotaDriver(path)
    finally:
        Path(path).unlink(missing_ok=True)


@contextmanager
def connected_stream(
    config: BotaConfig, *, driver_factory: Callable[[BotaConfig], _Driver] = _bota_driver
) -> Iterator[BotaClient]:
    """Configure and activate the driver, yield a client, then deactivate and shut down.

    No tare and no saved settings: the driver writes the SINC length for this session
    only. Raises RuntimeError if the driver cannot configure or activate (for example
    without raw-socket rights, or with the sensor unpowered or on the wrong interface).
    """
    driver = driver_factory(config)
    active = False
    try:
        if not driver.configure():
            raise RuntimeError(
                f"Bota driver could not configure on {config.interface}. {RAW_SOCKET_HINT}"
            )
        if not driver.activate():
            raise RuntimeError("Bota driver could not activate the sensor")
        active = True
        yield BotaClient(driver, config)
    except BaseException as exc:
        _close_driver(driver, active, primary=exc)
        raise
    _close_driver(driver, active, primary=None)


def _close_driver(driver: _Driver, active: bool, primary: BaseException | None) -> None:
    """Deactivate (if active) and shut down, attempting both whatever happens.

    A failed boolean result is logged. A cleanup exception never replaces `primary`: it
    is attached to it as a note. Without a primary error the first cleanup exception is
    raised after both steps were attempted.
    """
    steps = [("deactivate", driver.deactivate)] if active else []
    steps.append(("shutdown", driver.shutdown))
    errors: list[BaseException] = []
    for name, step in steps:
        try:
            if not step():
                _log.warning("Bota driver reported a failed %s", name)
        except BaseException as exc:  # noqa: BLE001 - every step must be attempted
            errors.append(exc)
    if not errors:
        return
    if primary is not None:
        for exc in errors:
            primary.add_note(f"while closing the Bota driver: {type(exc).__name__}: {exc}")
        return
    for exc in errors[1:]:
        errors[0].add_note(f"also while closing: {type(exc).__name__}: {exc}")
    raise errors[0]
