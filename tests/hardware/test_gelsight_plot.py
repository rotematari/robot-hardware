"""Exercise actual Qt RGB panels without requiring a screen or sensor."""

from __future__ import annotations

import importlib
import importlib.util
import os
import subprocess
import sys

import numpy as np
import pytest

from robot_hardware.gelsight.camera import GelSightCameraFrame, GelSightStreamFrame

pytestmark = pytest.mark.contract

MINI_A = "/dev/v4l/by-id/usb-GelSight_Inc_GelSight_Mini_AAAA-video-index0"
MINI_B = "/dev/v4l/by-id/usb-GelSight_Inc_GelSight_Mini_BBBB-video-index0"


@pytest.fixture
def app():
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    pytest.importorskip("PySide6")
    pytest.importorskip("pyqtgraph")
    from PySide6.QtWidgets import QApplication

    application = QApplication.instance() or QApplication([])
    yield application


def plot_module():
    assert importlib.util.find_spec("robot_hardware.gelsight.plot") is not None, "Viewer not implemented"
    return importlib.import_module("robot_hardware.gelsight.plot")


def rgb_frame(devices: tuple[str, ...], sequence: int = 0, value: int = 10) -> GelSightStreamFrame:
    cameras = tuple(
        GelSightCameraFrame(
            device=device,
            name="left" if device == MINI_A else None,
            width=4,
            height=3,
            fps_measured=0.0 if sequence == 0 else 25.0,
            rgb=np.full((3, 4, 3), value, dtype=np.uint8),
            mean_rgb=(float(value), float(value), float(value)),
        )
        for device in devices
    )
    return GelSightStreamFrame(sequence, float(sequence), cameras)


def test_cli_exposes_plot_without_importing_qt():
    result = subprocess.run(
        [
            sys.executable,
            "-c",
            "import sys; from robot_hardware.gelsight.cli import main; "
            "sys.modules['PySide6']=None; sys.modules['pyqtgraph']=None; "
            "main(['plot','--help'])",
        ],
        capture_output=True,
        text=True,
    )
    assert result.returncode == 0, result.stderr
    assert "--config" in result.stdout
    assert "--fps" not in result.stdout


def test_panels_show_all_cameras_and_mark_a_dropped_camera_stale(app):
    store = plot_module().LiveStore()
    store.push(rgb_frame((MINI_A, MINI_B), value=10), now=10)
    window = plot_module().LiveWindow(store, fps=60)
    try:
        window.refresh(now=10)
        assert set(window.panels) == {MINI_A, MINI_B}
        panel = window.panels[MINI_A]
        image = panel.image
        store.push(rgb_frame((MINI_A,), sequence=1, value=40), now=11.0)
        window.refresh(now=11.0)
        assert panel.image is image
        np.testing.assert_array_equal(panel.image.image[:, :, 0], np.full((4, 3), 40))
        assert "STALE" in window.panels[MINI_B].status_label.text()
        assert "LIVE" in window.panels[MINI_A].status_label.text()
    finally:
        window.close()


def test_panels_do_not_reupload_an_unchanged_frame(app):
    """Redrawing the same RGB array every timer tick makes the gel look unstable."""
    store = plot_module().LiveStore()
    store.push(rgb_frame((MINI_A,), value=10), now=10)
    window = plot_module().LiveWindow(store, fps=25)
    try:
        window.refresh(now=10)
        panel = window.panels[MINI_A]
        calls = {"n": 0}
        original = panel.image.setImage

        def counted(*args: object, **kwargs: object) -> None:
            calls["n"] += 1
            original(*args, **kwargs)

        panel.image.setImage = counted  # type: ignore[method-assign]
        window.refresh(now=10.02)
        assert calls["n"] == 0
        assert "age" in panel.status_label.text()
        store.push(rgb_frame((MINI_A,), sequence=1, value=40), now=10.04)
        window.refresh(now=10.04)
        assert calls["n"] == 1
        np.testing.assert_array_equal(panel.image.image[:, :, 0], np.full((4, 3), 40))
    finally:
        window.close()


def test_transport_failure_is_visible_and_returns_nonzero_result(app):
    store = plot_module().LiveStore()
    window = plot_module().LiveWindow(store, fps=60)
    try:
        store.fail(RuntimeError("Could not open camera device"))
        window.refresh()
        assert "Could not open camera device" in window.connection_label.text()
        assert window.exit_code == 1
    finally:
        window.close()
