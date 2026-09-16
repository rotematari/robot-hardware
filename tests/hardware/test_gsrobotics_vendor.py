"""Contract tests for the pinned gsrobotics vendor helper."""

from __future__ import annotations

import pytest

from robot_hardware.gelsight.camera import GelSightConfig

pytestmark = pytest.mark.contract

MINI0 = (
    "/dev/v4l/by-id/usb-Arducam_Technology_Co.__Ltd._GelSight_Mini_R0B_"
    "65JN-YZT1_65JNYZT1-video-index0"
)
MINI1 = (
    "/dev/v4l/by-id/usb-Arducam_Technology_Co.__Ltd._GelSight_Mini_R0B_"
    "65JN-YZT1_65JNYZT1-video-index1"
)
ZED = "/dev/v4l/by-id/usb-Technologies__Inc._ZED_2i_OV0001-video-index0"


def test_gsrobotics_root_requires_gelsightmini(tmp_path, monkeypatch) -> None:
    from robot_hardware.gelsight import gsrobotics_vendor as module

    monkeypatch.setattr(module, "_PACKAGE_ROOT", tmp_path)
    with pytest.raises(FileNotFoundError, match="vendor/gsrobotics"):
        module.gsrobotics_root()


def test_import_gsrobotics_appends_not_prepending(tmp_path, monkeypatch) -> None:
    import sys

    from robot_hardware.gelsight import gsrobotics_vendor as module

    vendor = tmp_path / "vendor" / "gsrobotics"
    (vendor / "utilities").mkdir(parents=True)
    (vendor / "utilities" / "gelsightmini.py").write_text("# fake\n")
    monkeypatch.setattr(module, "_PACKAGE_ROOT", tmp_path)
    before = list(sys.path)
    module.import_gsrobotics()
    try:
        assert str(vendor) in sys.path
        assert sys.path.index(str(vendor)) > 0
    finally:
        sys.path[:] = before


def test_resolve_liveview_devices_uses_minis_only(monkeypatch) -> None:
    from robot_hardware.gelsight import camera, gsrobotics_vendor

    monkeypatch.setattr(
        camera,
        "is_gelsight_mini",
        lambda device: device == MINI0,
    )
    devices = gsrobotics_vendor.resolve_liveview_devices(
        GelSightConfig(),
        nodes=[ZED, MINI0, MINI1],
    )
    assert devices == (MINI0,)


def test_vendor_select_index_maps_mini_path() -> None:
    from robot_hardware.gelsight import gsrobotics_vendor

    listing = {0: ZED, 1: MINI0, 2: MINI1}
    assert gsrobotics_vendor.vendor_select_index(MINI0, listing) == 1


def test_vendor_select_index_missing_path() -> None:
    from robot_hardware.gelsight import gsrobotics_vendor

    with pytest.raises(FileNotFoundError, match="does not include"):
        gsrobotics_vendor.vendor_select_index(MINI0, {0: ZED})
