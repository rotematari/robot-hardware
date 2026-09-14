"""Configure and read 1..N GelSight Mini UVC cameras."""

from __future__ import annotations

import array
import fcntl
import glob
import math
import os
import time
from collections.abc import Iterator, Sequence
from contextlib import contextmanager
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import draccus
import numpy as np
from draccus.utils import ParsingError

_WIDTH_RANGE = (1, 3280)
_HEIGHT_RANGE = (1, 2464)
_FPS_RANGE = (1, 25)
_PLOT_FPS_RANGE = (1, 120)
_TIMEOUT_MAX = 60.0
_BORDER_MAX = 0.5


def _require_int(value: object, name: str, minimum: int, maximum: int) -> int:
    if type(value) is not int or not minimum <= value <= maximum:
        raise ValueError(f"{name} must be an integer from {minimum} to {maximum}")
    return value


def _require_float(value: object, name: str) -> float:
    if type(value) is bool or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a real number")
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f"{name} must be a real number")
    return result


@dataclass
class GelSightCameraExpect:
    """Identify one camera that must open, with an optional label."""

    device: str
    name: str | None = None

    def __post_init__(self) -> None:
        if not isinstance(self.device, str) or not self.device.strip():
            raise ValueError("device must be an explicit nonempty camera path")
        if self.device.strip().lower() == "auto":
            raise ValueError("automatic device probing is disabled; select an explicit device")
        if self.name is not None and (not isinstance(self.name, str) or not self.name.strip()):
            raise ValueError("camera name must be a nonempty string when provided")


@dataclass
class GelSightConfig:
    """Select Mini capture settings and optional pinned cameras."""

    width: int = 320
    height: int = 240
    fps: int = 25
    timeout_s: float = 1.0
    border_fraction: float = 0.0
    plot_fps: int = 25
    cameras: list[GelSightCameraExpect] = field(default_factory=list)

    def __post_init__(self) -> None:
        self.width = _require_int(self.width, "width", *_WIDTH_RANGE)
        self.height = _require_int(self.height, "height", *_HEIGHT_RANGE)
        self.fps = _require_int(self.fps, "fps", *_FPS_RANGE)
        self.plot_fps = _require_int(self.plot_fps, "plot_fps", *_PLOT_FPS_RANGE)
        timeout = _require_float(self.timeout_s, "timeout_s")
        if not 0 < timeout <= _TIMEOUT_MAX:
            raise ValueError("timeout_s must be in (0, 60]")
        self.timeout_s = timeout
        border = _require_float(self.border_fraction, "border_fraction")
        if not 0 <= border < _BORDER_MAX:
            raise ValueError("border_fraction must be in [0, 0.5)")
        self.border_fraction = border
        cameras: list[GelSightCameraExpect] = []
        seen: set[str] = set()
        for item in self.cameras:
            camera = (
                item if isinstance(item, GelSightCameraExpect) else GelSightCameraExpect(**item)
            )
            if camera.device in seen:
                raise ValueError(f"duplicate camera device {camera.device}")
            seen.add(camera.device)
            cameras.append(camera)
        self.cameras = cameras

    @classmethod
    def from_yaml(cls, path: str | Path) -> GelSightConfig:
        """Load explicit settings from a Draccus YAML file."""
        with Path(path).open() as stream:
            try:
                loaded = draccus.load(cls, stream)
            except ParsingError as exc:
                if isinstance(exc.__cause__, ValueError):
                    raise exc.__cause__ from exc
                raise
        if not isinstance(loaded, cls):
            raise ValueError("configuration must decode to GelSightConfig")
        return loaded


@dataclass(frozen=True)
class GelSightCameraFrame:
    """One camera inside a grab round."""

    device: str
    name: str | None
    width: int
    height: int
    fps_measured: float
    rgb: np.ndarray
    mean_rgb: tuple[float, float, float]


@dataclass(frozen=True)
class GelSightStreamFrame:
    """One sequential grab of every open camera."""

    sequence: int
    time: float
    cameras: tuple[GelSightCameraFrame, ...]


_V4L2_CAP_VIDEO_CAPTURE = 0x00000001
_V4L2_CAP_DEVICE_CAPS = 0x80000000
_VIDIOC_QUERYCAP = 0x80685600


def list_video_nodes() -> list[str]:
    """Return `/dev/v4l/by-id` paths without opening devices."""
    return sorted(glob.glob("/dev/v4l/by-id/*"))


def _query_v4l_device_caps(device: str) -> int | None:
    """Return per-node V4L2 device_caps, or None if the node cannot be queried."""
    try:
        fd = os.open(device, os.O_RDONLY | os.O_NONBLOCK)
    except OSError:
        return None
    buf = array.array("B", [0] * 104)
    try:
        fcntl.ioctl(fd, _VIDIOC_QUERYCAP, buf, True)
    except OSError:
        return None
    finally:
        os.close(fd)
    capabilities = int.from_bytes(buf[84:88], "little")
    device_caps = int.from_bytes(buf[88:92], "little")
    if capabilities & _V4L2_CAP_DEVICE_CAPS:
        return device_caps
    return capabilities


def is_gelsight_mini(device: str) -> bool:
    """Match a Mini capture node, not its UVC metadata sibling."""
    name = Path(device).name.casefold()
    if "gelsight" not in name or "mini" not in name:
        return False
    caps = _query_v4l_device_caps(device)
    if caps is not None:
        return bool(caps & _V4L2_CAP_VIDEO_CAPTURE)
    return name.endswith("-video-index0")


def select_devices(config: GelSightConfig, nodes: Sequence[str] | None = None) -> tuple[str, ...]:
    """Resolve pinned cameras plus extra discovered Minis."""
    present = list(nodes) if nodes is not None else list_video_nodes()
    available = set(present)
    minis = [node for node in present if is_gelsight_mini(node)]
    expected = [camera.device for camera in config.cameras]
    if not expected:
        if not minis:
            raise ValueError("no GelSight Mini found in /dev/v4l/by-id")
        return tuple(sorted(minis))
    missing = [device for device in expected if device not in available]
    if missing:
        raise ValueError(f"camera {missing[0]} is missing from /dev/v4l/by-id")
    extras = sorted(node for node in minis if node not in expected)
    return tuple(expected + extras)


def snapshot_json(frame: GelSightStreamFrame) -> dict[str, object]:
    """Convert a snapshot to JSON-native numbers, omitting pixel arrays."""
    return {
        "sequence": frame.sequence,
        "time": float(frame.time),
        "cameras": [
            {
                "device": camera.device,
                "name": camera.name,
                "width": camera.width,
                "height": camera.height,
                "fps_measured": float(camera.fps_measured),
                "mean_rgb": [float(channel) for channel in camera.mean_rgb],
            }
            for camera in frame.cameras
        ],
    }


def _import_cv2() -> Any:
    try:
        import cv2
    except ModuleNotFoundError as exc:
        raise ModuleNotFoundError(
            "Install the hardware extra with `uv sync --extra gelsight` "
            "or use the standalone environment in docs/hardware-setup.md"
        ) from exc
    return cv2


def _crop_and_resize(cv2: Any, rgb: np.ndarray, config: GelSightConfig) -> np.ndarray:
    height, width = rgb.shape[:2]
    border = config.border_fraction
    if border > 0:
        y0 = int(round(height * border))
        x0 = int(round(width * border))
        y1 = int(round(height * (1.0 - border)))
        x1 = int(round(width * (1.0 - border)))
        rgb = rgb[y0:y1, x0:x1]
    if rgb.shape[0] != config.height or rgb.shape[1] != config.width:
        rgb = cv2.resize(rgb, (config.width, config.height), interpolation=cv2.INTER_AREA)
    return np.ascontiguousarray(rgb)


class GelSightClient:
    """Read sequential multi-camera snapshots from open VideoCapture handles."""

    def __init__(
        self,
        config: GelSightConfig,
        captures: Sequence[tuple[str, Any]],
        names: dict[str, str | None],
    ) -> None:
        self._config = config
        self._captures = list(captures)
        self._names = names
        self._sequence = 0
        self._previous: float | None = None

    def interrupt(self) -> None:
        """Release captures so a blocked reader can stop."""
        for _device, capture in self._captures:
            capture.release()

    def read(self) -> GelSightStreamFrame:
        """Return the next RGB snapshot for every open camera."""
        cv2 = _import_cv2()
        now = time.monotonic()
        fps = (
            0.0 if self._previous is None or now <= self._previous else 1.0 / (now - self._previous)
        )
        cameras: list[GelSightCameraFrame] = []
        for device, capture in self._captures:
            ok, bgr = capture.read()
            if not ok:
                raise RuntimeError(f"Failed to read frame from device: {device}")
            rgb = _crop_and_resize(cv2, cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB), self._config)
            mean = tuple(float(channel) for channel in np.mean(rgb.reshape(-1, 3), axis=0))
            cameras.append(
                GelSightCameraFrame(
                    device=device,
                    name=self._names.get(device),
                    width=int(rgb.shape[1]),
                    height=int(rgb.shape[0]),
                    fps_measured=fps,
                    rgb=rgb,
                    mean_rgb=(mean[0], mean[1], mean[2]),
                )
            )
        frame = GelSightStreamFrame(self._sequence, now, tuple(cameras))
        self._sequence += 1
        self._previous = now
        return frame


@contextmanager
def connected_stream(config: GelSightConfig) -> Iterator[GelSightClient]:
    """Yield a capture client and release every camera on context exit.

    Construction opens the selected UVC devices and does not record, track
    markers, or start vendor GUIs. The caller reads snapshots through the
    yielded client.
    """
    cv2 = _import_cv2()
    devices = select_devices(config)
    names = {camera.device: camera.name for camera in config.cameras}
    captures: list[tuple[str, Any]] = []
    try:
        for device in devices:
            capture = cv2.VideoCapture(device)
            if not capture.isOpened():
                capture.release()
                raise RuntimeError(f"Could not open camera device: {device}")
            capture.set(cv2.CAP_PROP_FRAME_WIDTH, config.width)
            capture.set(cv2.CAP_PROP_FRAME_HEIGHT, config.height)
            capture.set(cv2.CAP_PROP_FPS, config.fps)
            capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            captures.append((device, capture))
        yield GelSightClient(config, captures, names)
    finally:
        for _device, capture in captures:
            capture.release()
