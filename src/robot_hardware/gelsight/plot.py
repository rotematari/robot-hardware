"""Desktop RGB views; imported only by the plot command."""

from __future__ import annotations

import math
import signal
import threading
import time
from pathlib import Path

import numpy as np

# Select the installed PySide6 binding before PyQtGraph considers other Qt bindings.
# isort: off
from PySide6 import QtCore, QtGui, QtWidgets
import pyqtgraph as pg
# isort: on

from robot_hardware.gelsight.camera import (
    GelSightCameraFrame,
    GelSightClient,
    GelSightConfig,
    GelSightStreamFrame,
    connected_stream,
)

_STYLE = """
QMainWindow, QWidget { background: #111923; color: #e2eaf3; }
QLabel { background: transparent; }
QGroupBox { border: 1px solid #344456; border-radius: 8px; margin-top: 16px;
            padding: 12px; font-weight: bold; }
QGroupBox::title { subcontrol-origin: margin; left: 14px; padding: 0 6px; }
QScrollArea { border: none; }
"""
_STALE_S = 0.5


class CameraView:
    """Latest RGB frame and receive age for one panel."""

    def __init__(self, camera: GelSightCameraFrame, age_s: float) -> None:
        self.camera = camera
        self.age_s = age_s


class LiveStatus:
    def __init__(
        self,
        devices: tuple[str, ...],
        received: int,
        receive_age_s: float,
        error: str | None,
    ) -> None:
        self.devices = devices
        self.received = received
        self.receive_age_s = receive_age_s
        self.error = error


class LiveStore:
    """Share the latest RGB snapshot with the GUI without enqueueing frames."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._cameras: dict[str, GelSightCameraFrame] = {}
        self._updated: dict[str, float] = {}
        self._received = 0
        self._last_receive: float | None = None
        self._error: str | None = None

    def push(self, frame: GelSightStreamFrame, now: float | None = None) -> None:
        now = time.monotonic() if now is None else now
        with self._lock:
            self._received += 1
            self._last_receive = now
            for camera in frame.cameras:
                self._cameras[camera.device] = camera
                self._updated[camera.device] = now

    def fail(self, error: Exception) -> None:
        with self._lock:
            self._error = f"{type(error).__name__}: {error}"

    def status(self, now: float | None = None) -> LiveStatus:
        now = time.monotonic() if now is None else now
        with self._lock:
            age = now - self._last_receive if self._last_receive is not None else math.inf
            return LiveStatus(tuple(self._cameras), self._received, age, self._error)

    def view(self, device: str, *, now: float | None = None) -> CameraView:
        now = time.monotonic() if now is None else now
        with self._lock:
            camera = self._cameras[device]
            return CameraView(camera, now - self._updated[device])


class Receiver(threading.Thread):
    """Own one capture context and consume it outside the Qt thread."""

    def __init__(self, config: GelSightConfig, store: LiveStore) -> None:
        super().__init__(name="gelsight-receiver", daemon=True)
        self.config = config
        self.store = store
        self._stop_requested = threading.Event()
        self._client_lock = threading.Lock()
        self._client: GelSightClient | None = None

    def stop(self) -> None:
        self._stop_requested.set()
        with self._client_lock:
            if self._client is not None:
                self._client.interrupt()

    def run(self) -> None:
        try:
            with connected_stream(self.config) as client:
                with self._client_lock:
                    self._client = client
                try:
                    while not self._stop_requested.is_set():
                        self.store.push(client.read())
                finally:
                    with self._client_lock:
                        self._client = None
                        client.interrupt()
        except Exception as exc:
            if not self._stop_requested.is_set():
                self.store.fail(exc)


class CameraPanel(QtWidgets.QGroupBox):
    """One RGB image that stays visible when a later snapshot drops the camera."""

    def __init__(self, device: str, view: CameraView) -> None:
        super().__init__()
        self.device = device
        title = view.camera.name or Path(device).name
        self.setTitle(f"{title} · {view.camera.width} × {view.camera.height}")
        layout = QtWidgets.QVBoxLayout(self)
        self.plot = pg.PlotItem()
        self.plot.hideAxis("left")
        self.plot.hideAxis("bottom")
        self.plot.getViewBox().invertY(True)
        self.image = pg.ImageItem()
        self.plot.addItem(self.image)
        widget = pg.PlotWidget(plotItem=self.plot)
        widget.setMinimumHeight(180)
        layout.addWidget(widget)
        self.status_label = QtWidgets.QLabel()
        layout.addWidget(self.status_label)
        self._shown: GelSightCameraFrame | None = None
        self.update_view(view)

    def update_view(self, view: CameraView) -> None:
        if view.camera is not self._shown:
            rgb = np.ascontiguousarray(view.camera.rgb)
            self.image.setImage(np.transpose(rgb, (1, 0, 2)), autoLevels=False, levels=(0, 255))
            self._shown = view.camera
        state = "STALE" if view.age_s > _STALE_S else "LIVE"
        self.status_label.setText(
            f"{state} · {view.camera.device} · measured {view.camera.fps_measured:.1f} fps · "
            f"age {view.age_s * 1000:.0f} ms"
        )
        self.status_label.setStyleSheet(f"color: {'#ffca6b' if state == 'STALE' else '#a9bdcc'}")


class LiveWindow(QtWidgets.QMainWindow):
    def __init__(self, store: LiveStore, *, fps: int = 25) -> None:
        super().__init__()
        self.store = store
        self.panels: dict[str, CameraPanel] = {}
        self.exit_code = 0
        self.setWindowTitle("GelSight Mini · Live RGB")
        self.resize(960, 560)
        self.setStyleSheet(_STYLE)
        root = QtWidgets.QWidget()
        layout = QtWidgets.QVBoxLayout(root)
        layout.setContentsMargins(20, 16, 20, 16)
        title = QtWidgets.QLabel("GELSIGHT MINI  /  LIVE RGB")
        title.setStyleSheet("font-size: 20px; font-weight: bold; color: #63d8ed")
        layout.addWidget(title)
        self.connection_label = QtWidgets.QLabel("Opening cameras…")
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
        now = time.monotonic() if now is None else now
        status = self.store.status(now)
        for device in status.devices:
            view = self.store.view(device, now=now)
            panel = self.panels.get(device)
            if panel is None:
                panel = self.panels[device] = CameraPanel(device, view)
                self.pad_layout.insertWidget(len(self.panels) - 1, panel)
            panel.update_view(view)
        if status.error:
            self.exit_code = 1
            self.connection_label.setText(
                f"DISCONNECTED · {status.error} · Close and relaunch to reconnect."
            )
            self.connection_label.setStyleSheet("color: #ff9b96")
        else:
            state = (
                "WAITING"
                if status.received == 0
                else "STALE"
                if status.receive_age_s > _STALE_S
                else "CONNECTED"
            )
            age = f"{status.receive_age_s * 1000:.0f} ms" if status.received else "—"
            self.connection_label.setText(
                f"{state} · {status.received} snapshots · receive age {age}"
            )

    def closeEvent(self, event: QtGui.QCloseEvent) -> None:
        self.timer.stop()
        super().closeEvent(event)


def run_plot(config: GelSightConfig) -> int:
    """Run the viewer until closed; no Qt dependency reaches status/stream imports."""
    application = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    store = LiveStore()
    receiver = Receiver(config, store)
    window = LiveWindow(store, fps=config.plot_fps)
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
            raise RuntimeError("GelSight receiver did not stop within two seconds")
    return window.exit_code
