"""Contract tests for the authored gsrobotics liveview CLI."""

from __future__ import annotations

import subprocess
import sys

import pytest

from robot_hardware.gelsight.cli import main

pytestmark = pytest.mark.contract


def test_cli_exposes_liveview_without_importing_kivy() -> None:
    result = subprocess.run(
        [
            sys.executable,
            "-c",
            "import sys; from robot_hardware.gelsight.cli import main; "
            "sys.modules['kivy']=None; main(['liveview','--help'])",
        ],
        capture_output=True,
        text=True,
    )
    assert result.returncode == 0, result.stderr
    assert "--config" in result.stdout


def test_liveview_missing_vendor_is_actionable(monkeypatch) -> None:
    from robot_hardware.gelsight import gs_liveview

    def _boom(_config):
        raise FileNotFoundError("vendor/gsrobotics")

    monkeypatch.setattr(gs_liveview, "run_liveview", _boom)
    assert main(["liveview"]) == 1
