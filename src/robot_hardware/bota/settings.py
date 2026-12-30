"""Read the SensONE Gen 0 settings over EtherCAT SDO, and store "calibration on".

Object indices from Bota's Gen 0 user manual (Table 19). Uses pysoem, the maintained
Python EtherCAT master, because Bota's driver does not expose these objects for Gen 0.

The sensor reloads its stored settings at every EtherCAT INIT, so a setting survives
Bota's driver only if it is saved (object 0x8030:01 = 1). Our unit (SN000174) arrived
with the calibration matrix stored off and sent raw counts; on 15 Nov 2026 it
was stored on. `store_calibration_on` repeats that from a fresh INIT, so no
other setting is saved with it. Undo: write 0x8010:01 = 0 and save.
"""

from __future__ import annotations

import struct
import time
from collections.abc import Callable, Iterator
from contextlib import contextmanager
from typing import Any, Protocol

# (index, subindex, struct format, key)
OBJECTS: tuple[tuple[int, int, str, str], ...] = (
    (0x8010, 1, "<B", "calibration_matrix_active"),
    (0x8010, 2, "<B", "temperature_compensation_active"),
    (0x8010, 3, "<B", "imu_active"),
    (0x8006, 1, "<H", "sinc_length"),
    (0x8006, 2, "<B", "fir_disable"),
    (0x8006, 3, "<B", "fast_enable"),
    (0x8006, 4, "<B", "chop_enable"),
    (0x8011, 0, "<H", "sampling_rate_hz"),
    (0x8004, 0, "<B", "acceleration_range_code"),
    (0x8005, 0, "<B", "angular_rate_range_code"),
)
CALIBRATION = (0x8010, 1)
SAVE_COMMAND = (0x8030, 1)
SAVE_STATUS = (0x8030, 2)
SETTLE_S = 0.5  # the mailbox is not ready for SDO right after a state change


class _Slave(Protocol):
    name: str
    state: int

    def write_state(self) -> Any: ...

    def state_check(self, expected: int, timeout: int) -> int: ...

    def sdo_read(self, index: int, subindex: int) -> bytes: ...

    def sdo_write(self, index: int, subindex: int, data: bytes) -> Any: ...


def _to_state(slave: _Slave, state: int, sleep: Callable[[float], None]) -> None:
    slave.state = state
    slave.write_state()
    reached = slave.state_check(state, 2_000_000)
    sleep(SETTLE_S)
    if reached != state:
        raise RuntimeError(f"EtherCAT slave did not reach state 0x{state:02x} (at 0x{reached:02x})")


@contextmanager
def preop_slave(interface: str, *, sleep: Callable[[float], None] = time.sleep) -> Iterator[_Slave]:
    """Open the interface, take the single slave through INIT to PRE-OP, close afterwards."""
    import pysoem

    master = pysoem.Master()
    try:
        master.open(interface)
    except Exception as exc:
        raise RuntimeError(
            f"could not open {interface}: pysoem needs cap_net_raw and cap_net_admin "
            "(see docs/hardware-setup.md, 'Bota SensONE')"
        ) from exc
    try:
        count = master.config_init()
        if count != 1:
            raise RuntimeError(f"expected exactly one EtherCAT slave on {interface}, found {count}")
        slave = master.slaves[0]
        _to_state(slave, pysoem.INIT_STATE, sleep)
        _to_state(slave, pysoem.PREOP_STATE, sleep)
        yield slave
    finally:
        master.close()


def restart_slave(slave: _Slave, *, sleep: Callable[[float], None] = time.sleep) -> None:
    """INIT -> PRE-OP again: the sensor reloads its stored settings."""
    import pysoem

    _to_state(slave, pysoem.INIT_STATE, sleep)
    _to_state(slave, pysoem.PREOP_STATE, sleep)


def read_identity(slave: _Slave) -> dict[str, Any]:
    """Device name (0x1008), firmware (0x100A) and serial number (0x1018:04); read-only."""
    name = slave.sdo_read(0x1008, 0).rstrip(b"\x00").decode("ascii", "replace")
    firmware = slave.sdo_read(0x100A, 0).rstrip(b"\x00").decode("ascii", "replace")
    serial = int.from_bytes(slave.sdo_read(0x1018, 4), "little")
    return {"product_name": name, "firmware": firmware, "serial": serial}


def check_identity(slave: _Slave, product_name: str, serial_number: str) -> dict[str, Any]:
    """Refuse a device other than the configured one (e.g. "SN000174" means serial 174)."""
    identity = read_identity(slave)
    from robot_hardware.bota.stream import SERIAL_PATTERN

    match = SERIAL_PATTERN.fullmatch(serial_number)
    if match is None:
        raise ValueError(f'serial number {serial_number!r} is not like "SN000174" or "174"')
    expected = int(match.group(1))
    if identity["product_name"] != product_name or identity["serial"] != expected:
        raise RuntimeError(
            f"connected device is {identity['product_name']} serial {identity['serial']}, "
            f"configured {product_name} {serial_number}; nothing written"
        )
    return identity


def read_settings(slave: _Slave) -> dict[str, int]:
    """Read the configuration objects; nothing is written."""
    out: dict[str, int] = {}
    for index, sub, fmt, key in OBJECTS:
        raw = slave.sdo_read(index, sub)
        out[key] = int(struct.unpack(fmt, raw[: struct.calcsize(fmt)])[0])
    return out


def store_calibration_on(
    slave: _Slave,
    reopen: Callable[[], None],
    *,
    sleep: Callable[[float], None] = time.sleep,
) -> dict[str, int]:
    """Write 0x8010:01 = 1, save, restart the slave with `reopen` and read the value back.

    The slave must come from a fresh INIT -> PRE-OP (`preop_slave`), so the save stores
    the sensor's own settings plus this one change. Raises if the save reports an error
    or the value does not survive the restart.
    """
    before = slave.sdo_read(*CALIBRATION)[0]
    slave.sdo_write(*CALIBRATION, bytes([1]))
    slave.sdo_write(*SAVE_COMMAND, bytes([1]))
    sleep(1.0)
    status = int.from_bytes(slave.sdo_read(*SAVE_STATUS), "little")
    if status != 0:
        raise RuntimeError(f"save command failed with status {status}")
    reopen()
    after = slave.sdo_read(*CALIBRATION)[0]
    if after != 1:
        raise RuntimeError(f"calibration reads {after} after the restart; it was not stored")
    return {"before": int(before), "after": int(after), "save_status": status}
