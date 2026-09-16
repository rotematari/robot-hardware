"""Authored Kivy liveview that captures through pinned vendor GelSightMini."""

from __future__ import annotations

import os
from pathlib import Path

from robot_hardware.gelsight.camera import GelSightConfig
from robot_hardware.gelsight.gsrobotics_vendor import (
    import_gsrobotics,
    resolve_liveview_devices,
    vendor_select_index,
)

_DESKTOP = Path.home() / "Desktop"


def run_liveview(config: GelSightConfig) -> int:
    """Open the authored viewer; set KIVY_NO_ARGS before any Kivy import."""
    os.environ["KIVY_NO_ARGS"] = "1"
    import_gsrobotics()
    from kivy.app import App  # type: ignore[reportMissingImports]
    from kivy.clock import Clock  # type: ignore[reportMissingImports]
    from kivy.config import Config  # type: ignore[reportMissingImports]
    from kivy.core.window import Window  # type: ignore[reportMissingImports]
    from kivy.graphics.texture import Texture  # type: ignore[reportMissingImports]
    from kivy.metrics import dp  # type: ignore[reportMissingImports]
    from kivy.uix.boxlayout import BoxLayout  # type: ignore[reportMissingImports]
    from kivy.uix.button import Button  # type: ignore[reportMissingImports]
    from kivy.uix.image import Image  # type: ignore[reportMissingImports]
    from kivy.uix.label import Label  # type: ignore[reportMissingImports]
    from kivy.uix.slider import Slider  # type: ignore[reportMissingImports]
    from kivy.uix.spinner import Spinner  # type: ignore[reportMissingImports]
    from kivy.uix.widget import Widget  # type: ignore[reportMissingImports]
    from utilities.gelsightmini import GelSightMini  # type: ignore[reportMissingImports]
    from utilities.image_processing import (  # type: ignore[reportMissingImports]
        add_fps_count_overlay,
        rescale,
    )

    Config.set("input", "mouse", "mouse,multitouch_on_demand")
    devices = resolve_liveview_devices(config)
    fps = max(int(config.plot_fps), 1)

    class LiveViewApp(App):
        def __init__(self, **kwargs) -> None:
            super().__init__(**kwargs)
            self.cam: GelSightMini | None = None
            self.event = None
            self.recording = False

        def build(self):
            self.title = "GelSight Mini liveview"
            root = BoxLayout(orientation="vertical")
            bar = BoxLayout(orientation="horizontal", size_hint_y=None, height=dp(48), padding=dp(8))
            bar.add_widget(Label(text="Mini", size_hint_x=None, width=dp(60)))
            self.spinner = Spinner(text=devices[0], values=list(devices))
            self.spinner.bind(text=self._on_device)
            bar.add_widget(self.spinner)
            root.add_widget(bar)

            self.image = Image()
            root.add_widget(self.image)

            zoom = BoxLayout(orientation="horizontal", size_hint_y=None, height=dp(40), padding=dp(8))
            zoom.add_widget(Label(text="Zoom", size_hint_x=None, width=dp(60)))
            self.zoom = Slider(min=0.5, max=3.0, value=1.0)
            zoom.add_widget(self.zoom)
            root.add_widget(zoom)

            actions = BoxLayout(
                orientation="horizontal",
                size_hint_y=None,
                height=dp(48),
                padding=dp(8),
                spacing=dp(12),
            )
            save = Button(text="Save Image")
            save.bind(on_press=self._save)
            self.record_btn = Button(text="Start Recording")
            self.record_btn.bind(on_press=self._toggle_record)
            actions.add_widget(save)
            actions.add_widget(self.record_btn)
            root.add_widget(actions)
            root.add_widget(Widget(size_hint_y=None, height=dp(8)))
            Window.bind(on_key_down=self._on_key)
            Clock.schedule_once(lambda _dt: self._select(devices[0]), 0)
            return root

        def _on_device(self, _spinner, path: str) -> None:
            self._select(path)

        def _select(self, path: str) -> None:
            self._release()
            cam = GelSightMini(
                target_width=config.width,
                target_height=config.height,
                border_fraction=config.border_fraction,
            )
            cam.select_device(vendor_select_index(path))
            cam.start()
            self.cam = cam
            if self.event is None:
                self.event = Clock.schedule_interval(self._update, 1 / fps)

        def _update(self, dt: float) -> None:
            if self.cam is None:
                return
            frame = self.cam.update(dt)
            if frame is None:
                return
            scale = float(self.zoom.value)
            if scale != 1.0:
                frame = rescale(frame, scale=scale)
            add_fps_count_overlay(frame=frame, fps=self.cam.fps)
            texture = Texture.create(size=(frame.shape[1], frame.shape[0]), colorfmt="rgb")
            texture.blit_buffer(frame.tobytes(), colorfmt="rgb", bufferfmt="ubyte")
            texture.flip_vertical()
            self.image.texture = texture

        def _save(self, _button=None) -> None:
            if self.cam is not None:
                _DESKTOP.mkdir(parents=True, exist_ok=True)
                self.cam.save_screenshot(filepath=str(_DESKTOP))

        def _toggle_record(self, _button=None) -> None:
            if self.cam is None:
                return
            if self.recording:
                self.cam.stop_recording()
                self.recording = False
                self.record_btn.text = "Start Recording"
                return
            _DESKTOP.mkdir(parents=True, exist_ok=True)
            self.cam.start_recording(filepath=str(_DESKTOP))
            self.recording = True
            self.record_btn.text = "Stop Recording"

        def _on_key(self, _window, key, *_args) -> None:
            if key == 32:
                self._save()

        def _release(self) -> None:
            if self.cam is None:
                return
            if self.recording:
                self.cam.stop_recording()
                self.recording = False
            if self.cam.camera is not None:
                self.cam.camera.release()
            self.cam = None

        def on_stop(self) -> None:
            if self.event is not None:
                self.event.cancel()
                self.event = None
            self._release()

    LiveViewApp().run()
    return 0
