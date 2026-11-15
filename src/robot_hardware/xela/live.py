"""Bounded, GUI-independent history and read-only XELA acquisition."""

from __future__ import annotations

import math
import threading
import time
from collections import deque
from dataclasses import dataclass

import numpy as np

from robot_hardware.xela.stream import (
    XelaClient,
    XelaConfig,
    XelaSensorDropout,
    XelaSensorFrame,
    XelaStreamFrame,
    connected_stream,
)


@dataclass(frozen=True)
class LiveStatus:
    indices: tuple[int, ...]
    received: int
    broadcast_hz: float
    receive_age_s: float
    gaps: int
    resets: int
    error: str | None
    sensor_dropped: bool = False


@dataclass(frozen=True)
class PadView:
    sensor: XelaSensorFrame
    xyz: np.ndarray
    times: np.ndarray
    values: np.ndarray
    age_s: float
    has_baseline: bool
    overruns: int
    has_force: bool


def _force_xyz(sensor: XelaSensorFrame) -> np.ndarray:
    """Use vendor calibration only; missing/invalid force is a gap, never zero."""
    force = np.asarray(sensor.calibrated, dtype=np.float32)
    if force.size != sensor.xyz.size or not np.isfinite(force).all():
        return np.full(sensor.xyz.shape, np.nan, dtype=np.float32)
    return force.reshape(sensor.xyz.shape)


class _PadHistory:
    def __init__(self, sensor: XelaSensorFrame, capacity: int) -> None:
        self.sensor = sensor
        self.times = np.empty(capacity, dtype=np.float64)
        self.values = np.empty((capacity, *sensor.xyz.shape), dtype=np.float32)
        self.forces = np.empty_like(self.values)
        self.position = 0
        self.size = 0
        self.updated = 0.0
        self.baseline: np.ndarray | None = None
        self.overruns = 0

    def append(self, sensor: XelaSensorFrame, now: float, history_s: float) -> None:
        # A routine broadcast may repeat the last CAN update. UPS and other
        # metadata can still change, so retain the latest metadata either way.
        previous = self.sensor.time
        self.sensor = sensor
        if self.size and math.isfinite(sensor.time) and sensor.time > 0 and previous == sensor.time:
            return
        if self.size == len(self.times) and self.times[self.position] >= now - history_s:
            self.overruns += 1
        self.times[self.position] = now
        self.values[self.position] = sensor.xyz
        self.forces[self.position] = _force_xyz(sensor)
        self.updated = now
        self.position = (self.position + 1) % len(self.times)
        self.size = min(self.size + 1, len(self.times))


class LiveStore:
    """Share small snapshots with the GUI; never enqueue per-frame GUI work.

    Rings retain all taxels, but view() copies only the selected taxel's trace.
    The default capacity covers ten seconds at twice a 1 kHz broadcast rate.
    Expiring old history is normal; overwriting data still in the requested time
    window increments overruns. This buffer is not an experiment recorder.
    """

    def __init__(self, history_s: float = 10.0, capacity: int = 20000) -> None:
        if not math.isfinite(history_s) or history_s <= 0:
            raise ValueError("history_s must be positive and finite")
        if type(capacity) is not int or capacity < 1:
            raise ValueError("capacity must be a positive integer")
        self.history_s = history_s
        self.capacity = capacity
        self._lock = threading.Lock()
        self._pads: dict[int, _PadHistory] = {}
        self._arrivals: deque[float] = deque(maxlen=4096)
        self._received = 0
        self._sequence: int | None = None
        self._gaps = 0
        self._resets = 0
        self._error: str | None = None
        self._sensor_dropped = False

    def push(self, frame: XelaStreamFrame, now: float | None = None) -> None:
        now = time.monotonic() if now is None else now
        with self._lock:
            if self._sequence is not None:
                step = frame.sequence - self._sequence
                if step > 1:
                    self._gaps += step - 1
                elif step < 0:
                    self._resets += 1
            self._sequence = frame.sequence
            self._received += 1
            # A good snapshot ends a transport failure or a sensor dropout.
            self._error = None
            self._sensor_dropped = False
            self._arrivals.append(now)
            for sensor in frame.sensors:
                pad = self._pads.get(sensor.index)
                if pad is None or (pad.sensor.model, pad.sensor.xyz.shape) != (
                    sensor.model,
                    sensor.xyz.shape,
                ):
                    pad = self._pads[sensor.index] = _PadHistory(sensor, self.capacity)
                pad.append(sensor, now, self.history_s)

    def fail(self, error: Exception) -> None:
        """Record the current failure; the next good snapshot clears it."""
        with self._lock:
            self._sensor_dropped = isinstance(error, XelaSensorDropout)
            self._error = str(error) if self._sensor_dropped else f"{type(error).__name__}: {error}"

    def status(self, now: float | None = None) -> LiveStatus:
        now = time.monotonic() if now is None else now
        with self._lock:
            arrivals = [t for t in self._arrivals if t >= now - 1.0]
            elapsed = arrivals[-1] - arrivals[0] if len(arrivals) > 1 else 0.0
            return LiveStatus(
                tuple(sorted(self._pads)),
                self._received,
                (len(arrivals) - 1) / elapsed if elapsed > 0 else 0.0,
                now - self._arrivals[-1] if self._arrivals else math.inf,
                self._gaps,
                self._resets,
                self._error,
                self._sensor_dropped,
            )

    def set_baseline(self, index: int) -> None:
        """Capture a display-only reference; never issue a sensor command."""
        with self._lock:
            pad = self._pads[index]
            pad.baseline = pad.sensor.xyz.astype(np.float32)

    def view(
        self,
        index: int,
        taxel: tuple[int, int],
        *,
        now: float | None = None,
        delta: bool = False,
        force: bool = False,
    ) -> PadView:
        now = time.monotonic() if now is None else now
        with self._lock:
            pad = self._pads[index]
            row, col = taxel
            # A device at the same index can change layout while connected.
            row = min(max(row, 0), pad.sensor.xyz.shape[0] - 1)
            col = min(max(col, 0), pad.sensor.xyz.shape[1] - 1)
            order = (np.arange(pad.size) + pad.position - pad.size) % self.capacity
            order = order[pad.times[order] >= now - self.history_s]
            times = pad.times[order]
            calibrated = _force_xyz(pad.sensor)
            values = (pad.forces if force else pad.values)[order, row, col, :]
            xyz = calibrated if force else pad.sensor.xyz.astype(np.float32)
            if delta and not force and pad.baseline is not None:
                xyz -= pad.baseline
                values -= pad.baseline[row, col]
            return PadView(
                pad.sensor,
                xyz,
                times,
                values,
                now - pad.updated,
                pad.baseline is not None,
                pad.overruns,
                bool(np.isfinite(calibrated).all()),
            )


class Receiver(threading.Thread):
    """Own the connection outside the Qt thread and keep trying until stopped.

    A sensor dropout is ridden out on the open connection. Any other failure
    closes the transport and reconnects after retry_s. Both are reported through
    the store and clear with the next good snapshot.
    """

    def __init__(self, config: XelaConfig, store: LiveStore, *, retry_s: float = 1.0) -> None:
        super().__init__(name="xela-receiver", daemon=True)
        if not math.isfinite(retry_s) or retry_s <= 0:
            raise ValueError("retry_s must be positive and finite")
        self.config = config
        self.store = store
        self.retry_s = retry_s
        self._stop_requested = threading.Event()
        self._client_lock = threading.Lock()
        self._client: XelaClient | None = None

    def stop(self) -> None:
        self._stop_requested.set()
        with self._client_lock:
            if self._client is not None:
                self._client.interrupt()

    def run(self) -> None:
        while not self._stop_requested.is_set():
            try:
                self._receive()
            except ImportError as exc:
                self.store.fail(exc)  # A missing package does not heal by retrying.
                return
            except Exception as exc:
                if self._stop_requested.is_set():
                    return
                self.store.fail(exc)
            self._stop_requested.wait(self.retry_s)

    def _receive(self) -> None:
        import websocket

        with connected_stream(self.config) as client:
            with self._client_lock:
                self._client = client
            try:
                while not self._stop_requested.is_set():
                    try:
                        frame = client.read()
                    except (websocket.WebSocketTimeoutException, TimeoutError):
                        continue
                    except XelaSensorDropout as exc:
                        if not self._stop_requested.is_set():
                            self.store.fail(exc)
                        continue
                    self.store.push(frame)
            finally:
                with self._client_lock:
                    self._client = None
                    # Abort before the context closes, so a silent peer cannot
                    # stall websocket-client's graceful close handshake.
                    client.interrupt()
