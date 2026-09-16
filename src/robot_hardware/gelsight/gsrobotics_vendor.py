"""Locate the pinned gsrobotics tree without importing vendor or Kivy."""

from __future__ import annotations

import sys
from collections.abc import Mapping, Sequence
from pathlib import Path

from robot_hardware.gelsight.camera import GelSightConfig, select_devices

_PACKAGE_ROOT = Path(__file__).resolve().parents[3]
_VENDOR_RELATIVE = Path("vendor") / "gsrobotics"
_MINI_MODULE = Path("utilities") / "gelsightmini.py"

_MISSING = (
    "Pinned gsrobotics vendor is missing. From the PHD workspace root run: "
    "git submodule update --init --recursive packages/robot-hardware. "
    "From a robot-hardware checkout run: "
    "git submodule update --init --recursive vendor/gsrobotics"
)


def gsrobotics_root() -> Path:
    """Return the vendor checkout that contains utilities/gelsightmini.py."""
    root = _PACKAGE_ROOT / _VENDOR_RELATIVE
    if not (root / _MINI_MODULE).is_file():
        raise FileNotFoundError(_MISSING)
    return root


def import_gsrobotics() -> None:
    """Append the vendor root to sys.path so `utilities.*` imports resolve."""
    vendor = str(gsrobotics_root())
    if vendor not in sys.path:
        sys.path.append(vendor)


def resolve_liveview_devices(
    config: GelSightConfig,
    nodes: Sequence[str] | None = None,
) -> tuple[str, ...]:
    """Return Mini capture paths only; do not use vendor Camera.list_devices."""
    return select_devices(config, nodes)


def vendor_select_index(
    path: str,
    devices: Mapping[int, str] | None = None,
) -> int:
    """Map a Mini by-id path to the integer GelSightMini.select_device expects.

    On Linux the vendor looks up Camera.list_devices()[index]. Those keys follow
    glob order of /dev/v4l/by-id/* and include non-Mini nodes. Authored listing
    stays Mini-only; this translation is only for the vendor open call.
    """
    listing = devices
    if listing is None:
        from utilities.gelsightmini import Camera  # type: ignore[reportMissingImports]

        listing = Camera.list_devices()
    for index, device_path in listing.items():
        if device_path == path:
            return int(index)
    raise FileNotFoundError(
        f"Vendor camera listing does not include {path}. "
        "Confirm the Mini is connected and `gelsight-hardware ports` sees it."
    )
