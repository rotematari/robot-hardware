"""Contracts for the read-only GelSight Mini USB capture boundary."""

from __future__ import annotations

import json
import subprocess
import sys
from contextlib import contextmanager
from pathlib import Path
from types import ModuleType, SimpleNamespace
from typing import Any

import numpy as np
import pytest

from robot_hardware.gelsight import (
    GelSightCameraExpect,
    GelSightClient,
    GelSightConfig,
    cli,
    connected_stream,
)
from robot_hardware.gelsight.camera import select_devices

MINI_A = "/dev/v4l/by-id/usb-GelSight_Inc_GelSight_Mini_AAAA-video-index0"
MINI_A_META = "/dev/v4l/by-id/usb-GelSight_Inc_GelSight_Mini_AAAA-video-index1"
MINI_B = "/dev/v4l/by-id/usb-GelSight_Inc_GelSight_Mini_BBBB-video-index0"
MINI_C = "/dev/v4l/by-id/usb-GelSight_Inc_GelSight_Mini_CCCC-video-index0"
WEBCAM = "/dev/v4l/by-id/usb-Generic_Webcam_1234-video-index0"
WEBCAM_META = "/dev/v4l/by-id/usb-Generic_Webcam_1234-video-index1"
ARDUCAM_MINI = (
    "/dev/v4l/by-id/usb-Arducam_Technology_Co.__Ltd._GelSight_Mini_R0B_"
    "65JN-YZT1_65JNYZT1-video-index0"
)
ARDUCAM_MINI_META = (
    "/dev/v4l/by-id/usb-Arducam_Technology_Co.__Ltd._GelSight_Mini_R0B_"
    "65JN-YZT1_65JNYZT1-video-index1"
)


@pytest.mark.parametrize(
    "values",
    [
        {"width": 0},
        {"width": 3281},
        {"width": True},
        {"height": 0},
        {"height": 2465},
        {"height": False},
        {"fps": 0},
        {"fps": 26},
        {"fps": True},
        {"timeout_s": 0.0},
        {"timeout_s": 60.1},
        {"timeout_s": float("inf")},
        {"timeout_s": True},
        {"border_fraction": -0.01},
        {"border_fraction": 0.5},
        {"border_fraction": True},
        {"plot_fps": 0},
        {"plot_fps": 121},
        {"plot_fps": True},
        {"cameras": (GelSightCameraExpect(MINI_A), GelSightCameraExpect(MINI_A))},
    ],
)
@pytest.mark.contract
def test_config_rejects_unsafe_capture_settings(values: dict[str, object]) -> None:
    """Invalid sizes, rates, and duplicate devices must fail before a camera opens."""
    with pytest.raises((TypeError, ValueError)):
        GelSightConfig(**values)  # type: ignore[arg-type]


@pytest.mark.parametrize(
    "kwargs",
    [
        {"device": ""},
        {"device": "   "},
        {"device": "auto"},
        {"device": MINI_A, "name": ""},
        {"device": MINI_A, "name": "   "},
    ],
)
@pytest.mark.contract
def test_camera_expect_rejects_unsafe_identity(kwargs: dict[str, object]) -> None:
    """Pinned devices must be explicit paths with an optional nonempty name."""
    with pytest.raises((TypeError, ValueError)):
        GelSightCameraExpect(**kwargs)  # type: ignore[arg-type]


@pytest.mark.contract
def test_config_loads_draccus_yaml_and_validates_ranges(tmp_path: Path) -> None:
    """The file boundary must map capture settings through Draccus YAML."""
    path = tmp_path / "gelsight.yaml"
    path.write_text(
        "width: 640\n"
        "height: 480\n"
        "fps: 25\n"
        "timeout_s: 1.5\n"
        "border_fraction: 0.15\n"
        "plot_fps: 30\n"
        "cameras:\n"
        f'  - device: "{MINI_A}"\n'
        "    name: left\n"
        f'  - device: "{MINI_B}"\n'
    )

    config = GelSightConfig.from_yaml(path)

    assert config.width == 640
    assert config.height == 480
    assert config.fps == 25
    assert config.timeout_s == 1.5
    assert config.border_fraction == 0.15
    assert config.plot_fps == 30
    assert config.cameras[0] == GelSightCameraExpect(MINI_A, "left")
    assert config.cameras[1] == GelSightCameraExpect(MINI_B)


@pytest.mark.contract
def test_yaml_rejects_out_of_range_width(tmp_path: Path) -> None:
    """Range comments in the example file are enforced on load."""
    path = tmp_path / "gelsight.yaml"
    path.write_text("width: 3281\n")

    with pytest.raises(ValueError, match="width"):
        GelSightConfig.from_yaml(path)


class FakeCapture:
    """Record OpenCV open/read/release without touching a USB device."""

    def __init__(self, device: str, frame: np.ndarray) -> None:
        self.device = device
        self.frame = frame
        self.opened = True
        self.released = False
        self.props: dict[int, float] = {}

    def isOpened(self) -> bool:
        return self.opened and not self.released

    def read(self) -> tuple[bool, np.ndarray]:
        if not self.isOpened():
            return False, np.empty((0, 0, 3), dtype=np.uint8)
        return True, self.frame.copy()

    def set(self, prop: int, value: float) -> bool:
        self.props[prop] = float(value)
        return True

    def get(self, prop: int) -> float:
        return self.props.get(prop, 0.0)

    def release(self) -> None:
        self.released = True


def _bgr(value: int, height: int = 48, width: int = 64) -> np.ndarray:
    frame = np.empty((height, width, 3), dtype=np.uint8)
    frame[..., 0] = value
    frame[..., 1] = value + 1
    frame[..., 2] = value + 2
    return frame


def _install_fake_cv2(
    monkeypatch: pytest.MonkeyPatch,
    frames: dict[str, np.ndarray],
    *,
    nodes: list[str] | None = None,
) -> dict[str, FakeCapture]:
    captures: dict[str, FakeCapture] = {}

    def video_capture(device: str) -> FakeCapture:
        if device not in frames:
            capture = FakeCapture(device, _bgr(0))
            capture.opened = False
            captures[device] = capture
            return capture
        capture = FakeCapture(device, frames[device])
        captures[device] = capture
        return capture

    def resize(image: np.ndarray, dsize: tuple[int, int], interpolation: int = 0) -> np.ndarray:
        width, height = dsize
        rows = np.linspace(0, image.shape[0] - 1, height).astype(int)
        cols = np.linspace(0, image.shape[1] - 1, width).astype(int)
        return image[np.ix_(rows, cols)]

    module = ModuleType("cv2")
    module.CAP_PROP_FRAME_WIDTH = 3  # type: ignore[attr-defined]
    module.CAP_PROP_FRAME_HEIGHT = 4  # type: ignore[attr-defined]
    module.CAP_PROP_FPS = 5  # type: ignore[attr-defined]
    module.CAP_PROP_BUFFERSIZE = 38  # type: ignore[attr-defined]
    module.INTER_AREA = 1  # type: ignore[attr-defined]
    module.COLOR_BGR2RGB = 4  # type: ignore[attr-defined]
    module.VideoCapture = video_capture  # type: ignore[attr-defined]
    module.resize = resize  # type: ignore[attr-defined]
    module.cvtColor = lambda image, _code: image[..., ::-1]  # type: ignore[attr-defined]
    monkeypatch.setitem(sys.modules, "cv2", module)
    if nodes is not None:
        monkeypatch.setattr("robot_hardware.gelsight.camera.list_video_nodes", lambda: list(nodes))
    return captures


@pytest.mark.contract
def test_connected_stream_keeps_two_pinned_cameras_and_one_extra_mini(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """One snapshot must return pinned cameras first, then extra discovered Minis."""
    captures = _install_fake_cv2(
        monkeypatch,
        {MINI_A: _bgr(10), MINI_B: _bgr(20), MINI_C: _bgr(30), WEBCAM: _bgr(90)},
        nodes=[WEBCAM, MINI_C, MINI_A, MINI_B],
    )
    config = GelSightConfig(
        width=32,
        height=24,
        cameras=[GelSightCameraExpect(MINI_A, "left"), GelSightCameraExpect(MINI_B, "right")],
    )

    with connected_stream(config) as client:
        assert isinstance(client, GelSightClient)
        frame = client.read()

    assert [camera.device for camera in frame.cameras] == [MINI_A, MINI_B, MINI_C]
    assert [camera.name for camera in frame.cameras] == ["left", "right", None]
    assert frame.sequence == 0
    assert all(camera.rgb.shape == (24, 32, 3) for camera in frame.cameras)
    assert all(camera.rgb.dtype == np.uint8 for camera in frame.cameras)
    assert frame.cameras[0].mean_rgb[0] == pytest.approx(12.0)
    assert frame.cameras[1].mean_rgb[0] == pytest.approx(22.0)
    assert WEBCAM not in captures or not captures[WEBCAM].isOpened()
    assert all(captures[device].released for device in (MINI_A, MINI_B, MINI_C))
    for device in (MINI_A, MINI_B, MINI_C):
        assert captures[device].props[3] == 32
        assert captures[device].props[4] == 24
        assert captures[device].props[5] == 25


@pytest.mark.contract
def test_empty_cameras_opens_every_discovered_mini(monkeypatch: pytest.MonkeyPatch) -> None:
    """An empty camera list must open Mini by-id nodes and ignore other UVC devices."""
    _install_fake_cv2(
        monkeypatch,
        {MINI_A: _bgr(1), MINI_B: _bgr(2), WEBCAM: _bgr(9)},
        nodes=[WEBCAM, MINI_B, MINI_A],
    )

    with connected_stream(GelSightConfig()) as client:
        frame = client.read()

    assert [camera.device for camera in frame.cameras] == [MINI_A, MINI_B]


@pytest.mark.contract
def test_discovery_skips_uvc_metadata_nodes() -> None:
    """Each Mini also publishes a metadata sibling; that node is not a camera."""
    nodes = [
        WEBCAM,
        WEBCAM_META,
        ARDUCAM_MINI_META,
        ARDUCAM_MINI,
        MINI_A_META,
        MINI_A,
    ]

    devices = select_devices(GelSightConfig(), nodes)

    assert devices == (ARDUCAM_MINI, MINI_A)


@pytest.mark.contract
def test_live_mini_metadata_node_is_not_a_camera() -> None:
    """On a plugged-in Mini, device_caps must keep metadata siblings out of discovery."""
    from robot_hardware.gelsight.camera import is_gelsight_mini, list_video_nodes

    nodes = list_video_nodes()
    named = [
        node
        for node in nodes
        if "gelsight" in Path(node).name.casefold() and "mini" in Path(node).name.casefold()
    ]
    if not named:
        pytest.skip("no GelSight Mini in /dev/v4l/by-id")

    selected = select_devices(GelSightConfig(), nodes)
    assert selected
    for node in named:
        if node.endswith("video-index1"):
            assert node not in selected
            assert is_gelsight_mini(node) is False
        if node.endswith("video-index0"):
            assert node in selected
            assert is_gelsight_mini(node) is True


@pytest.mark.contract
def test_pinned_cameras_do_not_open_a_sibling_metadata_node(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Extras must be other capture Minis, not the pinned camera's metadata node."""
    captures = _install_fake_cv2(
        monkeypatch,
        {MINI_A: _bgr(1), MINI_B: _bgr(2), MINI_A_META: _bgr(9)},
        nodes=[MINI_A, MINI_A_META, MINI_B, WEBCAM],
    )
    config = GelSightConfig(cameras=[GelSightCameraExpect(MINI_A, "left")])

    with connected_stream(config) as client:
        frame = client.read()

    assert [camera.device for camera in frame.cameras] == [MINI_A, MINI_B]
    assert MINI_A_META not in captures


@pytest.mark.contract
def test_empty_cameras_fails_when_no_mini_is_present(monkeypatch: pytest.MonkeyPatch) -> None:
    """Discovery must not open a generic webcam as a Mini."""
    _install_fake_cv2(monkeypatch, {WEBCAM: _bgr(9)}, nodes=[WEBCAM])

    with pytest.raises(ValueError, match="GelSight Mini"), connected_stream(GelSightConfig()):
        pass


@pytest.mark.contract
def test_connected_stream_rejects_a_missing_expected_device(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Pinned paths must be present before a handle is yielded."""
    _install_fake_cv2(monkeypatch, {MINI_A: _bgr(1)}, nodes=[MINI_A])
    config = GelSightConfig(cameras=[GelSightCameraExpect(MINI_A), GelSightCameraExpect(MINI_B)])

    with pytest.raises(ValueError, match="BBBB"), connected_stream(config):
        pass


@pytest.mark.contract
def test_connected_stream_closes_after_caller_error(monkeypatch: pytest.MonkeyPatch) -> None:
    """Caller failures must not leak a successfully opened capture."""
    captures = _install_fake_cv2(monkeypatch, {MINI_A: _bgr(1)}, nodes=[MINI_A])
    config = GelSightConfig(cameras=[GelSightCameraExpect(MINI_A)])

    with pytest.raises(RuntimeError, match="caller failed"), connected_stream(config):
        raise RuntimeError("caller failed")

    assert captures[MINI_A].released


@pytest.mark.contract
def test_connected_stream_requests_a_single_opencv_buffer(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """A one-frame OpenCV buffer keeps the viewer on the newest grab."""
    captures = _install_fake_cv2(monkeypatch, {MINI_A: _bgr(1)}, nodes=[MINI_A])
    config = GelSightConfig(cameras=[GelSightCameraExpect(MINI_A)])

    with connected_stream(config):
        pass

    assert captures[MINI_A].props[38] == 1.0


@pytest.mark.contract
def test_first_frame_measured_fps_is_zero_then_positive(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """fps_measured is 0.0 on the first grab and 1/dt afterwards."""
    _install_fake_cv2(monkeypatch, {MINI_A: _bgr(1)}, nodes=[MINI_A])
    times = iter([10.0, 10.2])
    monkeypatch.setattr("robot_hardware.gelsight.camera.time.monotonic", lambda: next(times))
    config = GelSightConfig(cameras=[GelSightCameraExpect(MINI_A)])

    with connected_stream(config) as client:
        first = client.read()
        second = client.read()

    assert first.cameras[0].fps_measured == 0.0
    assert second.sequence == 1
    assert second.cameras[0].fps_measured == pytest.approx(5.0)


@pytest.mark.contract
def test_hardware_import_does_not_require_opencv() -> None:
    """Configuration and CLI discovery must remain usable before the extra is installed."""
    script = (
        "import sys; import robot_hardware; import robot_hardware.gelsight; import robot_hardware.gelsight.cli; "
        "assert 'cv2' not in sys.modules"
    )
    subprocess.run([sys.executable, "-c", script], check=True)


@pytest.mark.contract
def test_status_cli_emits_json_without_pixels(monkeypatch: pytest.MonkeyPatch, capsys: Any) -> None:
    """Status must serialize two cameras as JSON numbers, omit rgb, then release."""
    captures = _install_fake_cv2(
        monkeypatch,
        {MINI_A: _bgr(10), MINI_B: _bgr(20)},
        nodes=[MINI_A, MINI_B],
    )
    config = GelSightConfig(
        width=32,
        height=24,
        cameras=[GelSightCameraExpect(MINI_A, "left"), GelSightCameraExpect(MINI_B)],
    )

    @contextmanager
    def fake_connected(loaded: GelSightConfig):
        assert loaded.cameras[0].device == MINI_A
        with connected_stream(loaded) as client:
            yield client

    monkeypatch.setattr(cli, "connected_stream", fake_connected)
    monkeypatch.setattr(cli, "GelSightConfig", SimpleNamespace(from_yaml=lambda _path: config))

    assert cli.main(["status", "--config", "configs/hardware/gelsight.yaml"]) == 0
    result = json.loads(capsys.readouterr().out)
    assert result["sequence"] == 0
    assert "rgb" not in result["cameras"][0]
    assert [camera["device"] for camera in result["cameras"]] == [MINI_A, MINI_B]
    assert result["cameras"][0]["name"] == "left"
    assert result["cameras"][0]["width"] == 32
    assert result["cameras"][0]["height"] == 24
    assert result["cameras"][0]["mean_rgb"] == pytest.approx([12.0, 11.0, 10.0])
    assert captures[MINI_A].released


@pytest.mark.contract
def test_stream_cli_prints_each_snapshot_until_interrupt(
    monkeypatch: pytest.MonkeyPatch, capsys: Any
) -> None:
    """Stream must emit one JSON object per grab and exit cleanly on SIGINT."""

    class FakeClient:
        def __init__(self) -> None:
            self.closed = False
            self._remaining = 2

        def read(self) -> object:
            if self._remaining == 0:
                raise KeyboardInterrupt
            self._remaining -= 1
            from robot_hardware.gelsight.camera import GelSightCameraFrame, GelSightStreamFrame

            rgb = np.zeros((2, 2, 3), dtype=np.uint8)
            camera = GelSightCameraFrame(MINI_A, None, 2, 2, 0.0, rgb, (0.0, 0.0, 0.0))
            return GelSightStreamFrame(1 - self._remaining, 1.0, (camera,))

    client = FakeClient()

    @contextmanager
    def fake_connected(_config: GelSightConfig):
        try:
            yield client
        finally:
            client.closed = True

    monkeypatch.setattr(cli, "connected_stream", fake_connected)
    monkeypatch.setattr(
        cli, "GelSightConfig", SimpleNamespace(from_yaml=lambda _path: GelSightConfig())
    )

    assert cli.main(["stream", "--config", "unused.yaml"]) == 0
    lines = [line for line in capsys.readouterr().out.splitlines() if line]
    assert [json.loads(line)["sequence"] for line in lines] == [0, 1]
    assert client.closed


@pytest.mark.contract
def test_status_cli_reports_open_error(
    monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    """Open failures must remain visible and return a failing exit code."""

    @contextmanager
    def boom(_config: GelSightConfig):
        raise RuntimeError("Could not open camera device")
        yield  # pragma: no cover

    monkeypatch.setattr(cli, "connected_stream", boom)
    monkeypatch.setattr(
        cli, "GelSightConfig", SimpleNamespace(from_yaml=lambda _path: GelSightConfig())
    )

    assert cli.main(["status", "--config", "unused.yaml"]) == 1
    captured = capsys.readouterr()
    assert captured.out == ""
    assert "RuntimeError:" in captured.err
    assert "Could not open camera device" in captured.err


@pytest.mark.contract
def test_ports_cli_lists_by_id_nodes_without_opening(
    monkeypatch: pytest.MonkeyPatch, capsys: Any
) -> None:
    """Port enumeration must not construct a VideoCapture."""
    monkeypatch.setattr(
        "robot_hardware.gelsight.cli.list_video_nodes",
        lambda: [MINI_A, WEBCAM],
    )
    opened: list[str] = []

    def video_capture(device: str) -> FakeCapture:
        opened.append(device)
        return FakeCapture(device, _bgr(0))

    module = ModuleType("cv2")
    module.VideoCapture = video_capture  # type: ignore[attr-defined]
    monkeypatch.setitem(sys.modules, "cv2", module)

    assert cli.main(["ports"]) == 0
    result = json.loads(capsys.readouterr().out)
    assert [row["device"] for row in result] == [MINI_A, WEBCAM]
    assert opened == []


@pytest.mark.contract
def test_pinned_opencv_constructs_over_video_capture(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """The pinned OpenCV library must be the actual capture boundary."""
    cv2 = pytest.importorskip("cv2")
    capture = FakeCapture(MINI_A, _bgr(7, height=240, width=320))
    monkeypatch.setattr(cv2, "VideoCapture", lambda device: capture)
    monkeypatch.setattr("robot_hardware.gelsight.camera.list_video_nodes", lambda: [MINI_A])

    with connected_stream(GelSightConfig(cameras=[GelSightCameraExpect(MINI_A)])) as client:
        frame = client.read()

    assert capture.released
    assert frame.cameras[0].rgb.shape == (240, 320, 3)
    assert frame.cameras[0].rgb.dtype == np.uint8


@pytest.mark.contract
def test_cli_defaults_work_outside_a_checkout(tmp_path, monkeypatch):
    """Installed CLI defaults must not depend on a project-relative YAML file."""
    import argparse

    monkeypatch.chdir(tmp_path)
    config = cli._config_from_args(argparse.Namespace(config=None))
    assert config == GelSightConfig()
