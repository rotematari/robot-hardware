"""Append-only XELA recordings with per-pad and overall XYZ/force extrema."""

from __future__ import annotations

import json
import math
import signal
import threading
import time
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Any

import numpy as np

from robot_hardware.xela.stream import (
    XelaConfig,
    XelaSensorFrame,
    connected_stream,
    stream_frame_json,
)


@dataclass
class _Range:
    minimum: np.ndarray | None = None
    maximum: np.ndarray | None = None

    def add(self, xyz: np.ndarray) -> None:
        values = xyz.reshape(-1, 3)
        low, high = values.min(axis=0), values.max(axis=0)
        self.minimum = low if self.minimum is None else np.minimum(self.minimum, low)
        self.maximum = high if self.maximum is None else np.maximum(self.maximum, high)

    def json(self) -> dict[str, list] | None:
        if self.minimum is None or self.maximum is None:
            return None
        return {
            "min": self.minimum.tolist(),
            "max": self.maximum.tolist(),
            "max_abs": np.maximum(
                np.abs(self.minimum.astype(np.float64)), np.abs(self.maximum.astype(np.float64))
            ).tolist(),
        }


class _SensorStats:
    def __init__(self, sensor: XelaSensorFrame) -> None:
        self.model = sensor.model
        self.shape = sensor.xyz.shape
        self.raw = _Range()
        self.force = _Range()
        self.frames = 0
        self.calibrated_frames = 0
        self.invalid_calibrated_frames = 0
        self.repeated_timestamps = 0
        self.missing_broadcasts = 0
        self.last_timestamp: float | None = None

    def add(self, sensor: XelaSensorFrame) -> np.ndarray | None:
        self.raw.add(sensor.xyz)
        self.frames += 1
        if math.isfinite(sensor.time) and sensor.time > 0 and self.last_timestamp == sensor.time:
            self.repeated_timestamps += 1
        self.last_timestamp = sensor.time
        if sensor.calibrated is None:
            return None
        force = np.asarray(sensor.calibrated, dtype=np.float64)
        if force.size != sensor.xyz.size or not np.all(np.isfinite(force)):
            self.invalid_calibrated_frames += 1
            return None
        self.force.add(force)
        self.calibrated_frames += 1
        return force

    def json(self) -> dict[str, Any]:
        return {
            "model": self.model,
            "shape": list(self.shape),
            "frames": self.frames,
            "repeated_timestamps": self.repeated_timestamps,
            "missing_broadcasts": self.missing_broadcasts,
            "raw_counts": self.raw.json(),
            "calibrated_force_N": self.force.json(),
            "calibrated_frames": self.calibrated_frames,
            "invalid_calibrated_frames": self.invalid_calibrated_frames,
        }


def record_stream(
    config: XelaConfig,
    output: str | Path,
    *,
    duration_s: float = 60.0,
    sensor: int | None = None,
    note: str = "",
) -> dict[str, Any]:
    """Record all reported pads, or one selected 1-based server index.

    One sample record per received broadcast; no zeroing, deduplication or GUI
    downsampling. Write through a bounded file buffer and flush once per second.
    The last line contains extrema over individual taxels, not summed pad forces.
    Interrupted/error runs retain already-written samples and a status summary.
    File creation/write errors propagate, since a failed disk cannot promise a
    complete footer. Existing files are never overwritten.
    """
    if not math.isfinite(duration_s) or duration_s <= 0:
        raise ValueError("duration must be positive and finite")
    if sensor is not None and (type(sensor) is not int or not 1 <= sensor <= 64):
        raise ValueError("sensor must be a server index from 1 to 64")
    path = Path(output)
    path.parent.mkdir(parents=True, exist_ok=True)
    pads: dict[int, _SensorStats] = {}
    raw_range, force_range = _Range(), _Range()
    from websocket import WebSocketTimeoutException

    count = gaps = resets = receive_timeouts = 0
    previous_sequence: int | None = None
    status, error = "complete", None
    started = time.monotonic()
    with path.open("x", encoding="utf-8", buffering=1024 * 1024) as file:
        metadata = {
            "record_type": "metadata",
            "schema": "xela.recording.v1",
            "created_unix_s": time.time(),
            "host": config.host,
            "port": config.port,
            "selected_sensor": sensor,
            "requested_duration_s": duration_s,
            "note": note,
            "axes": ["x", "y", "z"],
            "xyz_units": "raw unsigned 16-bit counts",
            "layout": "row-major, cable to the right; xyz shape is rows x columns x 3",
            "force_axes": ["fx", "fy", "fz"],
            "calibrated_units": "N as reported by xela_server; calibration not independently verified",
            "maxima_scope": "individual taxel components across the recording, not summed pad forces",
            "timestamps": "time: server Unix s; sensor time: last CAN update; receive_monotonic_ns: host monotonic ns",
            "sampling": "every received broadcast retained, including repeated sensor timestamps",
        }
        file.write(json.dumps(metadata, allow_nan=False) + "\n")
        file.flush()
        try:
            with connected_stream(config) as client:
                started = time.monotonic()
                deadline = started + duration_s
                last_flush = started
                timer = threading.Timer(duration_s, client.interrupt)
                timer.daemon = True
                stop_requested = threading.Event()

                def request_stop(*_args: Any) -> None:
                    # Finish the current sample and its statistics atomically.
                    stop_requested.set()
                    client.interrupt()

                previous_sigint = None
                if threading.current_thread() is threading.main_thread():
                    previous_sigint = signal.signal(signal.SIGINT, request_stop)
                timer.start()
                try:
                    while time.monotonic() < deadline and not stop_requested.is_set():
                        try:
                            frame = client.read()
                        except (WebSocketTimeoutException, TimeoutError):
                            receive_timeouts += 1
                            continue
                        except Exception:
                            if time.monotonic() >= deadline or stop_requested.is_set():
                                break
                            raise
                        received_ns = time.monotonic_ns()
                        received_unix = time.time()
                        if time.monotonic() >= deadline or stop_requested.is_set():
                            break
                        selected = tuple(
                            s for s in frame.sensors if sensor is None or s.index == sensor
                        )
                        if not selected:
                            raise ValueError(f"sensor {sensor} is missing from the broadcast")
                        # Keep statistics from distinct layouts/models separate by
                        # stopping rather than silently mixing a changed device.
                        for pad in selected:
                            old = pads.get(pad.index)
                            if old and (old.model, old.shape) != (pad.model, pad.xyz.shape):
                                raise ValueError(
                                    f"sensor {pad.index} changed model or layout during recording"
                                )
                        payload = stream_frame_json(replace(frame, sensors=selected))
                        payload.update(
                            record_type="sample",
                            receive_unix_s=received_unix,
                            receive_monotonic_ns=received_ns,
                            elapsed_s=(received_ns / 1e9) - started,
                        )
                        # Only count complete records successfully handed to the writer.
                        file.write(
                            json.dumps(payload, allow_nan=False, separators=(",", ":")) + "\n"
                        )
                        count += 1
                        if previous_sequence is not None:
                            step = frame.sequence - previous_sequence
                            gaps += max(0, step - 1)
                            resets += int(step < 0)
                        previous_sequence = frame.sequence
                        present = {p.index for p in selected}
                        for index, stats in pads.items():
                            if index not in present:
                                stats.missing_broadcasts += 1
                        for pad in selected:
                            if pad.index not in pads:
                                pads[pad.index] = _SensorStats(pad)
                            force = pads[pad.index].add(pad)
                            raw_range.add(pad.xyz)
                            if force is not None:
                                force_range.add(force)
                        now = time.monotonic()
                        if now - last_flush >= 1.0:
                            file.flush()
                            last_flush = now
                    if stop_requested.is_set():
                        status = "interrupted"
                finally:
                    timer.cancel()
                    client.interrupt()
                    timer.join()
                    if previous_sigint is not None:
                        signal.signal(signal.SIGINT, previous_sigint)
        except KeyboardInterrupt:
            status = "interrupted"
        except OSError as exc:
            # Socket errors also derive from OSError; try to preserve their
            # status. If the file itself failed, writing/flushing below raises.
            status, error = "error", f"{type(exc).__name__}: {exc}"
        except Exception as exc:
            status, error = "error", f"{type(exc).__name__}: {exc}"
        if status == "complete" and count == 0:
            status = "empty"
        summary = {
            "record_type": "summary",
            "status": status,
            "error": error,
            "output": str(path),
            "duration_s": time.monotonic() - started,
            "broadcasts": count,
            "sequence_gaps": gaps,
            "sequence_resets": resets,
            "receive_timeouts": receive_timeouts,
            "axes": ["x", "y", "z"],
            "force_axes": ["fx", "fy", "fz"],
            "force_source": "xela_server calibration; not independently verified",
            "maxima_scope": "individual taxels, not summed pad forces",
            "sensors": {str(index): stats.json() for index, stats in sorted(pads.items())},
            "overall": {"raw_counts": raw_range.json(), "calibrated_force_N": force_range.json()},
        }
        file.write(json.dumps(summary, allow_nan=False) + "\n")
        file.flush()
    return summary
