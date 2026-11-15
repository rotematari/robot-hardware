"""Exercise actual Qt widgets without requiring a screen or sensor."""

from __future__ import annotations

import importlib
import importlib.util
import os
import subprocess
import sys

import numpy as np
import pytest

from robot_hardware.xela.cli import main
from tests.hardware.test_xela_live import frame, live_module

pytestmark = pytest.mark.contract


@pytest.fixture
def app():
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    pytest.importorskip("PySide6")
    pytest.importorskip("pyqtgraph")
    from PySide6.QtWidgets import QApplication

    application = QApplication.instance() or QApplication([])
    yield application


def plot_module():
    assert importlib.util.find_spec("robot_hardware.xela.plot") is not None, "Viewer not implemented"
    return importlib.import_module("robot_hardware.xela.plot")


def test_cli_exposes_plot_without_importing_qt():
    result = subprocess.run(
        [
            sys.executable,
            "-c",
            "import sys; from robot_hardware.xela.cli import main; "
            "sys.modules['PySide6']=None; sys.modules['pyqtgraph']=None; "
            "main(['plot','--help'])",
        ],
        capture_output=True,
        text=True,
    )
    assert result.returncode == 0, result.stderr
    assert "--fps" in result.stdout


@pytest.mark.parametrize("option,value", [("--fps", "0"), ("--history", "nan")])
def test_cli_rejects_invalid_plot_settings_before_connecting(option, value, capsys):
    assert main(["plot", "--host", "127.0.0.1", option, value]) == 1
    assert capsys.readouterr().err


def test_panels_show_all_pads_and_update_existing_images_and_selected_trace(app):
    store = live_module().LiveStore()
    store.push(frame(indices=(1, 3)), now=10)
    window = plot_module().LiveWindow(store, fps=60)
    try:
        window.refresh(now=10)
        assert set(window.panels) == {1, 3}
        panel = window.panels[1]
        image = panel.image
        panel.capture_baseline()
        store.push(frame(2, 2, 90, indices=(1, 3)), now=10.1)
        window.refresh(now=10.1)
        assert panel.image is image
        np.testing.assert_array_equal(panel.image.image, np.full((4, 6), -10))
        x, y = panel.curves[0].getData()
        np.testing.assert_allclose(x, [-0.1, 0], atol=1e-10)
        np.testing.assert_array_equal(y, [0, -10])
        panel.select_taxel(2, 5)
        assert panel.taxel == (2, 5)
        window.refresh(now=12)
        assert "STALE" in panel.status_label.text()
    finally:
        window.close()


def test_transport_failure_is_visible_retries_and_clears_on_recovery(app, capsys):
    store = live_module().LiveStore()
    window = plot_module().LiveWindow(store, fps=60)
    try:
        store.fail(ConnectionRefusedError("server unavailable"))
        window.refresh()
        window.refresh()
        text = window.connection_label.text()
        assert text.startswith("DISCONNECTED")
        assert "server unavailable" in text
        assert "retrying" in text
        assert window.exit_code == 1
        store.push(frame(1, 1.0), now=1.0)
        window.refresh(now=1.0)
        assert window.connection_label.text().startswith("CONNECTED")
        assert window.exit_code == 0
        # One line per change of state, not one per display refresh.
        lines = capsys.readouterr().err.splitlines()
        assert len(lines) == 2
        assert "server unavailable" in lines[0]
        assert "restored" in lines[1]
    finally:
        window.close()


def test_sensor_dropout_is_named_as_a_dropout(app, capsys):
    from robot_hardware.xela.stream import XelaSensorDropout

    store = live_module().LiveStore()
    window = plot_module().LiveWindow(store, fps=60)
    try:
        store.push(frame(1, 1.0), now=1.0)
        store.fail(XelaSensorDropout("sensor 1 dropped: xela_server reports no data from it"))
        window.refresh(now=1.1)
        text = window.connection_label.text()
        assert text.startswith("SENSOR DROPPED")
        assert "sensor 1 dropped" in text
        assert "resumes automatically" in text
        assert window.exit_code == 1
        assert "sensor 1 dropped" in capsys.readouterr().err
    finally:
        window.close()


def test_heatmap_click_maps_to_row_major_taxel(app):
    from PySide6.QtCore import QPointF

    store = live_module().LiveStore()
    store.push(frame(), now=10)
    window = plot_module().LiveWindow(store, fps=60)
    try:
        window.show()
        window.refresh(now=10)
        app.processEvents()
        panel = window.panels[1]
        point = panel.map_plot.getViewBox().mapViewToScene(QPointF(4.5, 1.5))
        panel.select_at(point)
        assert panel.taxel == (1, 4)
    finally:
        window.close()


@pytest.mark.parametrize("peak", [4321, 9999])
def test_dense_trace_bounds_drawing_work_without_hiding_a_single_sample_peak(app, peak):
    store = live_module().LiveStore()
    for i in range(10000):
        store.push(frame(i + 1, i + 1, 40000 if i == peak else 30000), now=i / 1000)
    window = plot_module().LiveWindow(store, fps=60)
    try:
        window.show()
        window.refresh(now=10)
        app.processEvents()
        window.refresh(now=10)
        panel = window.panels[1]
        _, displayed = panel.curves[0].getData()
        assert max(displayed) == 40000
        assert min(displayed) == 30000
        assert len(displayed) <= 2 * int(panel.trace.getViewBox().width()) + 2
    finally:
        window.close()


def test_datasheet_ranges_use_separate_shear_and_normal_axes(app):
    from dataclasses import replace

    packet = frame()
    packet = replace(
        packet, sensors=(replace(packet.sensors[0], calibrated=tuple([0.2, -0.3, 4.0] * 24)),)
    )
    store = live_module().LiveStore()
    store.push(packet, now=10)
    window = plot_module().LiveWindow(store)
    try:
        window.refresh(now=10)
        panel = window.panels[1]
        assert panel.mode.currentText() == "Force (N)"
        assert panel.z_min.value() == 0
        assert panel.z_max.value() == 7.35
        assert panel.shear_scale.value() == 0.87
        np.testing.assert_allclose(panel.trace.getViewBox().viewRange()[1], [-0.87, 0.87])
        np.testing.assert_allclose(panel.z_view.viewRange()[1], [0, 7.35])
        np.testing.assert_allclose(panel.image.image, 4.0)
        assert "assumed" in panel.range_label.text()
        panel.sensitivity.setCurrentIndex(1)
        assert panel.z_max.value() == 6.98
        assert panel.shear_scale.value() == 0.92
        panel.capture_baseline()
        assert panel.z_max.value() == 8065
        assert panel.shear_scale.value() == 1100
        store.push(frame(2, 2), now=10.1)
        panel.mode.setCurrentIndex(2)
        window.refresh(now=10.1)
        assert np.isnan(panel.image.image).all()
        assert "unavailable" in panel.status_label.text()
    finally:
        window.close()


def test_force_peak_next_to_calibration_gap_survives_display_reduction(app):
    values = np.zeros((10000, 3), dtype=np.float32)
    values[4321] = [0.8, -0.8, 7]
    values[4322] = np.nan
    times, shown = plot_module()._peak_envelope(np.arange(len(values)), values, 600)
    np.testing.assert_allclose(np.nanmax(shown, axis=0), [0.8, 0, 7])
    np.testing.assert_allclose(np.nanmin(shown, axis=0), [0, -0.8, 0])
    assert np.isnan(shown).all(axis=1).any()
    assert len(times) <= 3 * 600 + 1
