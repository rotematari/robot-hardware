"""Desktop taxel maps and rolling XYZ traces; imported only by the plot command."""

from __future__ import annotations

import math
import signal
import sys
import time
from collections import deque
from dataclasses import replace

import numpy as np

# Select the installed PySide6 binding before PyQtGraph considers other Qt bindings.
# isort: off
from PySide6 import QtCore, QtGui, QtWidgets
import pyqtgraph as pg
# isort: on

from robot_hardware.xela.live import LiveStore, PadView, Receiver
from robot_hardware.xela.stream import XelaConfig

# uSPa46 / XR1946 specsheet, July 23 2025, Table 1 (per taxel).
# (shear N, compression N, shear delta counts, compression delta counts).
_RANGES = {"H": (0.87, 7.35, 1388, 10085), "L": (0.92, 6.98, 1100, 8065)}

_STYLE = """
QMainWindow, QWidget { background: #111923; color: #e2eaf3; }
QLabel { background: transparent; }
QGroupBox { border: 1px solid #344456; border-radius: 8px; margin-top: 16px;
            padding: 12px; font-weight: bold; }
QGroupBox::title { subcontrol-origin: margin; left: 14px; padding: 0 6px; }
QPushButton, QComboBox, QDoubleSpinBox { background: #223344; border: 1px solid #486076;
    border-radius: 4px; padding: 5px; min-height: 20px; }
QPushButton:hover { background: #31516b; }
QScrollArea { border: none; }
"""


def _peak_envelope(
    times: np.ndarray, values: np.ndarray, width: int
) -> tuple[np.ndarray, np.ndarray]:
    """Draw extrema per pixel, plus a gap marker for bins with missing values.

    Only the display arrays are reduced. Keep the newest endpoint as well; the
    full history remains available in LiveStore when selecting a different taxel.
    """
    if len(times) <= width or len(times) < 2:
        return times, values
    stride = math.ceil(len(times) / max(width, 1))
    starts = np.arange(0, len(times), stride)
    ends = np.minimum(starts + stride - 1, len(times) - 1)
    missing = np.logical_or.reduceat(np.isnan(values).any(axis=1), starts)
    points = 3 if missing.any() else 2
    x = np.repeat((times[starts] + times[ends]) / 2, points)
    y = np.empty((points * len(starts), 3), dtype=values.dtype)
    # fmin/fmax retain finite peaks adjacent to a calibration gap. The extra
    # separator flags bins containing missing samples without unbounded drawing.
    y[0::points] = np.fmin.reduceat(values, starts, axis=0)
    y[1::points] = np.fmax.reduceat(values, starts, axis=0)
    if points == 3:
        y[2::points] = y[1::points]
        y[2::points][missing] = np.nan
    return np.append(x, times[-1]), np.concatenate((y, values[-1:]), axis=0)


class SensorPanel(QtWidgets.QGroupBox):
    """One persistent heatmap and three curves, independent of receive cadence."""

    def __init__(self, store: LiveStore, index: int, view: PadView) -> None:
        super().__init__()
        self.store, self.index = store, index
        self.taxel = (0, 0)
        self.shape = view.xyz.shape[:2]
        self.setTitle(f"Sensor {index} · {view.sensor.model} · {self.shape[0]} × {self.shape[1]}")
        layout = QtWidgets.QVBoxLayout(self)
        controls = QtWidgets.QHBoxLayout()
        self.mode = QtWidgets.QComboBox()
        self.mode.addItems(["Raw counts", "Delta counts", "Force (N)"])
        self.known_model = view.sensor.model in {"uSPa46", "XR1946"}
        self.sensitivity = QtWidgets.QComboBox()
        self.sensitivity.addItems(["H (assumed default)", "L"])
        self.sensitivity.setEnabled(self.known_model)
        self.sensitivity.setToolTip(
            "Display preset only. Does not read or change hardware sensitivity."
        )
        self.sensitivity.currentIndexChanged.connect(self._mode_changed)
        baseline = QtWidgets.QPushButton("Use current baseline")
        baseline.setToolTip("Subtract this snapshot in the viewer only; no sensor command is sent.")
        baseline.clicked.connect(self.capture_baseline)
        self.mode.currentIndexChanged.connect(self._mode_changed)
        controls.addWidget(self.mode)
        controls.addWidget(baseline)
        controls.addWidget(self.sensitivity)
        controls.addStretch()
        self.selection_label = QtWidgets.QLabel("Taxel 1 · row 1, column 1")
        controls.addWidget(self.selection_label)
        layout.addLayout(controls)
        self.range_label = QtWidgets.QLabel()
        self.range_label.setWordWrap(True)
        layout.addWidget(self.range_label)

        plots = QtWidgets.QHBoxLayout()
        self.map_plot = pg.PlotItem()
        self.map_widget = pg.PlotWidget(background="#111923", plotItem=self.map_plot)
        self.map_widget.setMinimumSize(330, 250)
        self.map_widget.setMaximumHeight(300)
        self.map_plot.setTitle("Z map · click a taxel")
        map_layout = self.map_plot.layout
        assert isinstance(map_layout, QtWidgets.QGraphicsGridLayout)
        map_layout.setContentsMargins(0, 0, 0, 12)
        self.map_plot.getViewBox().setAspectLocked(True)
        self.map_plot.getViewBox().invertY(True)
        self.map_plot.getViewBox().setMouseEnabled(x=False, y=False)
        self.map_plot.hideAxis("bottom")
        self.map_plot.hideAxis("left")
        self.image = pg.ImageItem(axisOrder="row-major")
        self.map_plot.addItem(self.image)
        self.colorbar = pg.ColorBarItem(
            values=(0, 65535),
            colorMap=pg.colormap.get("viridis"),
            interactive=False,
            label="counts",
        )
        self.colorbar.setImageItem(self.image, insert_in=self.map_plot)
        self.arrows = pg.PlotDataItem(pen=pg.mkPen("#ffffff", width=1), connect="pairs")
        self.map_plot.addItem(self.arrows)
        self.selected = pg.ScatterPlotItem(
            size=17, pen=pg.mkPen("#ffca6b", width=2), brush=None, symbol="s"
        )
        self.map_plot.addItem(self.selected)
        scene = self.map_widget.scene()
        assert isinstance(scene, pg.GraphicsScene)
        scene.sigMouseClicked.connect(lambda event: self.select_at(event.scenePos()))
        plots.addWidget(self.map_widget, 2)

        self.trace = pg.PlotItem()
        self.trace_widget = pg.PlotWidget(background="#111923", plotItem=self.trace)
        self.trace_widget.setMinimumSize(430, 250)
        self.trace_widget.setMaximumHeight(300)
        self.trace.addLegend(offset=(12, 8))
        self.trace.setLabel("bottom", "Time before now", units="s")
        self.trace.setLabel("left", "Raw counts")
        self.trace.getViewBox().setXRange(-store.history_s, 0, padding=0)
        self.trace.getViewBox().setYRange(0, 65535, padding=0)
        self.trace.getViewBox().setMouseEnabled(x=False, y=True)
        self.trace.showGrid(x=True, y=True, alpha=0.15)
        self.trace.getAxis("left").enableAutoSIPrefix(False)
        self.trace.getAxis("right").enableAutoSIPrefix(False)
        self.z_view = pg.ViewBox()
        self.trace.scene().addItem(self.z_view)
        self.trace.showAxis("right")
        self.trace.getAxis("right").linkToView(self.z_view)
        self.z_view.setXLink(self.trace)
        self.z_view.setMouseEnabled(x=False, y=True)
        self.trace.getViewBox().sigResized.connect(self._sync_z_view)
        self.curves = [
            self.trace.plot(pen=pg.mkPen(color, width=1), name=axis)
            for axis, color in zip("XY", ("#63d8ed", "#ffca6b"), strict=True)
        ]
        z_curve = pg.PlotDataItem(pen=pg.mkPen("#e991c5", width=1), name="Z (right axis)")
        self.z_view.addItem(z_curve)
        assert self.trace.legend is not None
        self.trace.legend.addItem(z_curve, "Z (right axis)")
        self.curves.append(z_curve)
        for curve in self.curves:
            curve.setClipToView(True)
        plots.addWidget(self.trace_widget, 3)
        layout.addLayout(plots)

        scales = QtWidgets.QHBoxLayout()
        self.z_min = self._scale(0, -65535, 65534)
        self.z_max = self._scale(65535, -65534, 65535)
        self.shear_scale = self._scale(2000, 1, 65535)
        self.shear_label = QtWidgets.QLabel("XY counts / arrow")
        for name, widget in (
            ("Z min", self.z_min),
            ("Z max", self.z_max),
        ):
            scales.addWidget(QtWidgets.QLabel(name))
            scales.addWidget(widget)
        scales.addWidget(self.shear_label)
        scales.addWidget(self.shear_scale)
        for widget in (self.z_min, self.z_max, self.shear_scale):
            widget.valueChanged.connect(self._apply_scales)
        scales.addStretch()
        layout.addLayout(scales)
        self.status_label = QtWidgets.QLabel()
        self.status_label.setWordWrap(True)
        layout.addWidget(self.status_label)
        self.select_taxel(0, 0)
        self.mode.setCurrentIndex(2 if view.has_force else 0)
        self._mode_changed()
        self._sync_z_view()

    def _sync_z_view(self) -> None:
        self.z_view.setGeometry(self.trace.getViewBox().sceneBoundingRect())
        self.z_view.linkedViewChanged(self.trace.getViewBox(), pg.ViewBox.XAxis)

    def _apply_scales(self) -> None:
        low, high = self.z_min.value(), self.z_max.value()
        if low < high:
            self.z_view.setYRange(low, high, padding=0)
        shear = self.shear_scale.value()
        self.trace.getViewBox().setYRange(
            0 if self.mode.currentIndex() == 0 else -shear,
            65535 if self.mode.currentIndex() == 0 else shear,
            padding=0,
        )

    @staticmethod
    def _scale(value: float, low: float, high: float) -> QtWidgets.QDoubleSpinBox:
        widget = QtWidgets.QDoubleSpinBox()
        widget.setRange(low, high)
        widget.setDecimals(0)
        widget.setValue(value)
        widget.setSingleStep(100)
        return widget

    def capture_baseline(self) -> None:
        self.store.set_baseline(self.index)
        self.mode.setCurrentIndex(1)

    def _mode_changed(self) -> None:
        mode = self.mode.currentIndex()
        sensitivity = "H" if self.sensitivity.currentIndex() == 0 else "L"
        shear_n, z_n, shear_counts, z_counts = _RANGES[sensitivity]
        for widget in (self.z_min, self.z_max, self.shear_scale):
            widget.blockSignals(True)
            widget.setDecimals(3 if mode == 2 else 0)
            widget.setSingleStep(0.1 if mode == 2 else 100)
        self.shear_scale.setMinimum(0.001 if mode == 2 else 1)
        self.z_min.setValue(0)
        self.z_max.setValue(
            (z_n if self.known_model else 10)
            if mode == 2
            else (z_counts if self.known_model else 2000)
            if mode == 1
            else 65535
        )
        self.shear_scale.setValue(
            (shear_n if self.known_model else 1)
            if mode == 2
            else shear_counts
            if self.known_model
            else 2000
        )
        for widget in (self.z_min, self.z_max, self.shear_scale):
            widget.blockSignals(False)
        units = "N" if mode == 2 else "delta counts" if mode == 1 else "raw counts"
        self.trace.setLabel("left", f"X / Y · {units}")
        self.trace.setLabel("right", f"Z · {units}")
        self.colorbar.getAxis("left").setLabel(units)
        self.colorbar.axis.enableAutoSIPrefix(False)
        self.shear_label.setText(f"XY {units} / arrow")
        self.range_label.setText(
            f"{sensitivity} preset (hardware setting assumed): per taxel Fx/Fy ±{shear_n} N; "
            f"Fz 0–{z_n} N. Display limits only; not whole-pad limits."
            if self.known_model
            else "No datasheet preset for this model; set display limits manually."
        )
        self._apply_scales()

    def select_taxel(self, row: int, col: int) -> None:
        rows, cols = self.shape
        self.taxel = (min(max(row, 0), rows - 1), min(max(col, 0), cols - 1))
        row, col = self.taxel
        self.selected.setData([col + 0.5], [row + 0.5])
        self.selection_label.setText(
            f"Taxel {row * cols + col + 1} · row {row + 1}, column {col + 1}"
        )

    def select_at(self, scene_pos: QtCore.QPointF) -> None:
        point = self.map_plot.getViewBox().mapSceneToView(scene_pos)
        if 0 <= point.x() < self.shape[1] and 0 <= point.y() < self.shape[0]:
            self.select_taxel(math.floor(point.y()), math.floor(point.x()))

    def update_view(self, view: PadView, now: float) -> None:
        delta = self.mode.currentIndex() == 1
        force = self.mode.currentIndex() == 2
        if delta and not view.has_baseline:
            self.mode.setCurrentIndex(0)
            delta = False
        low, high = self.z_min.value(), self.z_max.value()
        if low >= high:
            high = low + 1
        if self.colorbar.levels() != (low, high):
            self.colorbar.setLevels((low, high))
        self.image.setImage(
            np.ascontiguousarray(view.xyz[:, :, 2]), autoLevels=False, levels=(low, high)
        )
        x, y = _peak_envelope(view.times, view.values, max(1, int(self.trace.getViewBox().width())))
        for axis, curve in enumerate(self.curves):
            curve.setData(x - now, y[:, axis])
        if delta or (force and view.has_force):
            rows, cols = np.indices(self.shape)
            centers = np.column_stack((cols.ravel() + 0.5, rows.ravel() + 0.5))
            vectors = view.xyz[:, :, :2].reshape(-1, 2).copy()
            vectors[:, 1] *= -1  # Display convention: +X right, +Y up.
            vectors *= 0.42 / self.shear_scale.value()
            lengths = np.linalg.norm(vectors, axis=1)
            vectors /= np.maximum(lengths / 0.42, 1)[:, None]
            ends = centers + vectors
            normal = np.column_stack((-vectors[:, 1], vectors[:, 0]))
            heads = ends - 0.3 * vectors
            segments = np.stack(
                (centers, ends, ends, heads + 0.2 * normal, ends, heads - 0.2 * normal), axis=1
            ).reshape(-1, 2)
            self.arrows.setData(segments[:, 0], segments[:, 1])
        else:
            self.arrows.setData([], [])
        ups = np.asarray(view.sensor.ups or (), dtype=float)
        ups = ups[np.isfinite(ups)]
        rates = f"{ups.min():.1f}–{ups.max():.1f} Hz" if ups.size else "unavailable"
        state = "STALE" if view.age_s > 0.5 else "LIVE"
        stamp = (
            "update"
            if math.isfinite(view.sensor.time) and view.sensor.time > 0
            else "receive (no sensor timestamp)"
        )
        shear = (
            "XY arrows: +X right, +Y up; clipped to cell"
            if delta or (force and view.has_force)
            else "Calibrated force unavailable"
            if force
            else "Capture a baseline for XY arrows"
        )
        self.status_label.setText(
            f"{state} · {stamp} age {view.age_s * 1000:.0f} ms · taxel UPS {rates} · "
            f"history overruns {view.overruns}\n{shear} · row-major, cable to the right"
            + (" · server calibration (not independently verified)" if force else "")
        )
        self.status_label.setStyleSheet(f"color: {'#ffca6b' if state == 'STALE' else '#a9bdcc'}")


class LiveWindow(QtWidgets.QMainWindow):
    def __init__(self, store: LiveStore, *, fps: int = 60) -> None:
        super().__init__()
        self.store = store
        self.panels: dict[int, SensorPanel] = {}
        self.exit_code = 0
        self._reported_error: str | None = None
        self.refresh_times: deque[float] = deque(maxlen=240)
        self.refresh_cost_ms: deque[float] = deque(maxlen=600)
        self.setWindowTitle("XELA · Live tactile sensors")
        self.resize(1180, 560)
        self.setStyleSheet(_STYLE)
        root = QtWidgets.QWidget()
        layout = QtWidgets.QVBoxLayout(root)
        layout.setContentsMargins(20, 16, 20, 16)
        title = QtWidgets.QLabel("XELA  /  LIVE TACTILE")
        title.setStyleSheet("font-size: 20px; font-weight: bold; color: #63d8ed")
        layout.addWidget(title)
        self.connection_label = QtWidgets.QLabel("Connecting to sensor server…")
        self.connection_label.setWordWrap(True)
        layout.addWidget(self.connection_label)
        scroll = QtWidgets.QScrollArea()
        scroll.setWidgetResizable(True)
        container = QtWidgets.QWidget()
        self.pad_layout = QtWidgets.QVBoxLayout(container)
        self.pad_layout.setContentsMargins(0, 0, 0, 0)
        self.pad_layout.addStretch()
        scroll.setWidget(container)
        layout.addWidget(scroll)
        self.setCentralWidget(root)
        self.timer = QtCore.QTimer(self)
        self.timer.setTimerType(QtCore.Qt.TimerType.PreciseTimer)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(round(1000 / fps))

    def refresh(self, *, now: float | None = None) -> None:
        started = time.perf_counter()
        now = time.monotonic() if now is None else now
        status = self.store.status(now)
        for index in status.indices:
            panel = self.panels.get(index)
            view = self.store.view(
                index,
                panel.taxel if panel else (0, 0),
                now=now,
                delta=panel is not None and panel.mode.currentIndex() == 1,
                force=panel is not None and panel.mode.currentIndex() == 2,
            )
            if panel is not None and (
                panel.shape != view.xyz.shape[:2] or panel.property("model") != view.sensor.model
            ):
                self.pad_layout.removeWidget(panel)
                panel.deleteLater()
                panel = None
            if panel is None:
                panel = self.panels[index] = SensorPanel(self.store, index, view)
                panel.setProperty("model", view.sensor.model)
                self.pad_layout.insertWidget(len(self.panels) - 1, panel)
                view = self.store.view(
                    index, panel.taxel, now=now, force=panel.mode.currentIndex() == 2
                )
            panel.update_view(view, now)
        self.refresh_times.append(now)
        recent = [t for t in self.refresh_times if t >= now - 1]
        fps = (
            (len(recent) - 1) / (recent[-1] - recent[0])
            if len(recent) > 1 and recent[-1] > recent[0]
            else 0
        )
        # The exit status reflects the state at close, not a failure that has healed.
        self.exit_code = 1 if status.error else 0
        if status.error != self._reported_error:
            # One line per change of state, so a dropout leaves a record in the terminal.
            print(
                f"{time.strftime('%H:%M:%S')} XELA viewer: " + (status.error or "data restored"),
                file=sys.stderr,
                flush=True,
            )
            self._reported_error = status.error
        if status.error:
            self.connection_label.setText(
                f"SENSOR DROPPED · {status.error} · waiting for data, resumes automatically"
                if status.sensor_dropped
                else f"DISCONNECTED · {status.error} · retrying every second"
            )
            self.connection_label.setStyleSheet(
                "color: #ff9b96; font-size: 15px; font-weight: bold"
            )
        else:
            self.connection_label.setStyleSheet("")
            state = (
                "WAITING"
                if status.received == 0
                else "STALE"
                if status.receive_age_s > 0.5
                else "CONNECTED"
            )
            age = f"{status.receive_age_s * 1000:.0f} ms" if status.received else "—"
            self.connection_label.setText(
                f"{state} · {status.broadcast_hz:.0f} broadcasts/s · {fps:.0f} display FPS · "
                f"receive age {age} · sequence gaps {status.gaps} · resets {status.resets}"
            )
        self.refresh_cost_ms.append((time.perf_counter() - started) * 1000)

    def closeEvent(self, event: QtGui.QCloseEvent) -> None:
        self.timer.stop()
        super().closeEvent(event)


def run_plot(config: XelaConfig, *, fps: int = 60, history_s: float = 10.0) -> int:
    """Run the viewer until closed; no Qt dependency reaches status/stream imports."""
    if not 1 <= fps <= 120 or not math.isfinite(history_s) or not 0 < history_s <= 60:
        raise ValueError("fps must be 1..120 and history must be positive and at most 60 seconds")
    application = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    store = LiveStore(history_s=history_s, capacity=math.ceil(history_s * 2000))
    # Bound idle receive waits so window close also stops a quiet connection.
    receiver = Receiver(replace(config, timeout_s=min(config.timeout_s, 1.0)), store)
    window = LiveWindow(store, fps=fps)
    previous_sigint = signal.signal(signal.SIGINT, lambda *_: window.close())
    try:
        window.show()
        receiver.start()
        application.exec()
    finally:
        receiver.stop()
        receiver.join(timeout=2.0)
        signal.signal(signal.SIGINT, previous_sigint)
        if receiver.is_alive():
            raise RuntimeError("XELA receiver did not stop within two seconds")
    return window.exit_code
