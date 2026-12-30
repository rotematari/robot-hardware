"""Bota SensONE client: config checks, one sample per sensor update, recording, settings."""

from __future__ import annotations

import json
import struct
from types import SimpleNamespace
from typing import Any

import pytest

from robot_hardware.bota import settings as sdo
from robot_hardware.bota.cli import main as cli_main
from robot_hardware.bota.stream import BotaClient, BotaConfig, connected_stream, sample_json

pytestmark = pytest.mark.contract


def frame(fx=1.0, ts=0, invalid=False):
    return SimpleNamespace(
        force=[fx, 2.0, 3.0],
        torque=[0.1, 0.2, 0.3],
        acceleration=[-9.8, 0.0, 0.1],
        angular_rate=[0.0, 0.001, 0.0],
        temperature=34.5,
        timestamp=ts,
        status=SimpleNamespace(invalid=invalid),
    )


class FakeDriver:
    def __init__(self, frames, configure=True, activate=True):
        self.frames = list(frames)
        self.ok = (configure, activate)
        self.calls = []

    def configure(self):
        self.calls.append("configure")
        return self.ok[0]

    def activate(self):
        self.calls.append("activate")
        return self.ok[1]

    def deactivate(self):
        self.calls.append("deactivate")
        return True

    def shutdown(self):
        self.calls.append("shutdown")
        return True

    def read_frame(self):
        return self.frames.pop(0) if len(self.frames) > 1 else self.frames[0]


def test_config_rejects_bad_values():
    with pytest.raises(ValueError, match="interface"):
        BotaConfig(interface=" ")
    with pytest.raises(ValueError, match="sinc_length"):
        BotaConfig(interface="eth0", sinc_length=1)
    with pytest.raises(ValueError, match="poll_sleep_us"):
        BotaConfig(interface="eth0", poll_sleep_us=float("nan"))


def test_config_from_toml_and_driver_json(tmp_path):
    path = tmp_path / "bota.toml"
    path.write_text('[bota]\ninterface = "enx1"\nsinc_length = 64\n')
    cfg = BotaConfig.from_toml(path)
    driver = cfg.driver_config()["driver_config"]
    assert driver["communication_interface_name"] == "CANopen_over_EtherCAT_gen0"
    assert driver["communication_interface_params"] == {"network_interface": "enx1"}
    assert driver["sensor_operation_params"] == {"sinc_length": 64}
    with pytest.raises(ValueError, match=r"\[bota\]"):
        (tmp_path / "x.toml").write_text("[other]\n")
        BotaConfig.from_toml(tmp_path / "x.toml")


def test_client_returns_each_update_once():
    # The driver repeats a frame until the sensor updates; only changes are samples.
    driver = FakeDriver([frame(1.0, 10), frame(1.0, 20), frame(1.0, 30), frame(1.5, 40)])
    client = BotaClient(driver, BotaConfig(interface="eth0"), sleep=lambda _s: None)
    first, second = client.read(), client.read()
    assert first.force == (1.0, 2.0, 3.0) and first.driver_timestamp_us == 10
    assert second.force[0] == 1.5 and second.driver_timestamp_us == 40
    assert client.polls == 4
    assert second.receive_monotonic_ns >= first.receive_monotonic_ns


def test_client_times_out_without_updates():
    now = [0.0]

    def tick(_s):
        now[0] += 0.4

    client = BotaClient(
        FakeDriver([frame()]),
        BotaConfig(interface="eth0", sample_timeout_s=1.0),
        sleep=tick,
        monotonic=lambda: now[0],
    )
    client.read()
    with pytest.raises(TimeoutError):
        client.read()


def test_connected_stream_lifecycle_and_failures():
    driver = FakeDriver([frame()])
    with connected_stream(BotaConfig(interface="eth0"), driver_factory=lambda _c: driver) as client:
        client.read()
    assert driver.calls == ["configure", "activate", "deactivate", "shutdown"]
    bad = FakeDriver([frame()], configure=False)
    with (
        pytest.raises(RuntimeError, match="raw-socket"),
        connected_stream(BotaConfig(interface="eth0"), driver_factory=lambda _c: bad),
    ):
        pass
    assert bad.calls == ["configure", "shutdown"]


def test_sample_json_nulls_nonfinite():
    client = BotaClient(FakeDriver([frame(float("nan"))]), BotaConfig(interface="eth0"))
    record = sample_json(client.read())
    force = record["force_N"]
    assert isinstance(force, list) and force[0] is None
    json.dumps(record, allow_nan=False)


def test_record_writes_metadata_samples_summary(tmp_path, monkeypatch):
    from robot_hardware.bota import record as rec

    frames = [frame(1.0 + i * 0.01, i) for i in range(50)]
    driver = FakeDriver(frames)

    def stream(config):
        return connected_stream(config, driver_factory=lambda _c: driver)

    monkeypatch.setattr(rec, "connected_stream", stream)
    out = tmp_path / "r.jsonl"
    summary = rec.record_stream(
        BotaConfig(interface="eth0", sample_timeout_s=0.05), out, duration_s=0.2
    )
    lines = [json.loads(x) for x in out.read_text().splitlines()]
    assert lines[0]["record_type"] == "metadata" and lines[-1]["record_type"] == "summary"
    samples = [x for x in lines if x["record_type"] == "sample"]
    assert summary["samples"] == len(samples) == 50
    assert summary["status"] == "error" and "TimeoutError" in summary["error"]  # driver ran dry
    assert summary["polls"] >= 50  # counted on the error path too
    assert summary["wrench"]["mean"][0] == pytest.approx(1.245, abs=1e-6)
    with pytest.raises(FileExistsError):
        rec.record_stream(BotaConfig(interface="eth0"), out, duration_s=0.1)


class FakeSlave:
    name = "BFT-SENS-ECAT-M8"

    def __init__(self, keeps=True, save_status=0):
        self.state = 0
        self.mem = {
            (0x8010, 1): 0,
            (0x8010, 2): 0,
            (0x8010, 3): 0,
            (0x8006, 1): 384,
            (0x8006, 2): 1,
            (0x8006, 3): 0,
            (0x8006, 4): 0,
            (0x8011, 0): 800,
            (0x8004, 0): 3,
            (0x8005, 0): 3,
            (0x8030, 2): save_status,
        }
        self.keeps = keeps
        self.writes = []

    def write_state(self):
        pass

    def state_check(self, expected: int, timeout: int) -> int:  # noqa: ARG002
        return expected

    identity = {
        (0x1008, 0): b"BFT-SENS-ECAT-M8\x00\x00",
        (0x100A, 0): b"1.3.8-dirty-R",
        (0x1018, 4): (174).to_bytes(4, "little"),
    }

    def sdo_read(self, index: int, subindex: int) -> bytes:
        sub = subindex
        if (index, sub) in self.identity:
            return self.identity[(index, sub)]
        value = self.mem[(index, sub)]
        return (
            struct.pack("<H", value)
            if (index, sub) in ((0x8006, 1), (0x8011, 0))
            else bytes([value])
        )

    def sdo_write(self, index: int, subindex: int, data: bytes) -> None:
        sub = subindex
        self.writes.append((index, sub, data))
        if (index, sub) == (0x8010, 1):
            self.mem[(index, sub)] = data[0]

    def reload(self):
        if not self.keeps:
            self.mem[(0x8010, 1)] = 0


def test_read_settings_decodes_and_writes_nothing():
    slave = FakeSlave()
    values = sdo.read_settings(slave)
    assert values["calibration_matrix_active"] == 0
    assert values["sinc_length"] == 384 and values["sampling_rate_hz"] == 800
    assert slave.writes == []


def test_store_calibration_on_writes_then_saves_and_verifies():
    slave = FakeSlave()
    result = sdo.store_calibration_on(slave, slave.reload, sleep=lambda _s: None)
    assert result == {"before": 0, "after": 1, "save_status": 0}
    assert slave.writes == [(0x8010, 1, b"\x01"), (0x8030, 1, b"\x01")]


def test_store_calibration_on_detects_failures():
    with pytest.raises(RuntimeError, match="status 5"):
        sdo.store_calibration_on(FakeSlave(save_status=5), lambda: None, sleep=lambda _s: None)
    lost = FakeSlave(keeps=False)
    with pytest.raises(RuntimeError, match="not stored"):
        sdo.store_calibration_on(lost, lost.reload, sleep=lambda _s: None)


def test_cli_requires_yes_for_calibration(capsys):
    assert cli_main(["calibration-on", "--interface", "eth0"]) == 1
    assert "--yes" in capsys.readouterr().err


# --- Failure cases -------------------------------------------------


def test_record_keeps_summary_with_nonfinite_wrench(tmp_path, monkeypatch):
    from robot_hardware.bota import record as rec

    frames = [frame(float("nan"), 0), frame(1.0, 1), frame(2.0, 2)]
    monkeypatch.setattr(
        rec,
        "connected_stream",
        lambda config: connected_stream(config, driver_factory=lambda _c: FakeDriver(frames)),
    )
    out = tmp_path / "nan.jsonl"
    summary = rec.record_stream(
        BotaConfig(interface="eth0", sample_timeout_s=0.02), out, duration_s=0.2
    )
    last = json.loads(out.read_text().splitlines()[-1])
    assert last["record_type"] == "summary" and last["samples"] == 3
    assert summary["nonfinite_wrench_samples"] == 1
    assert summary["wrench"]["mean"][0] == pytest.approx(1.5)


def test_shutdown_runs_when_deactivate_raises():
    class Boom(FakeDriver):
        def deactivate(self):
            self.calls.append("deactivate")
            raise KeyboardInterrupt

    driver = Boom([frame()])
    with (
        pytest.raises(KeyboardInterrupt),
        connected_stream(BotaConfig(interface="eth0"), driver_factory=lambda _c: driver),
    ):
        pass
    assert driver.calls[-2:] == ["deactivate", "shutdown"]


def test_repeated_nan_frame_is_one_sample_and_invalid_change_counts():
    driver = FakeDriver(
        [frame(float("nan")), frame(float("nan")), frame(float("nan"), invalid=True)]
    )
    client = BotaClient(driver, BotaConfig(interface="eth0"), sleep=lambda _s: None)
    first = client.read()
    second = client.read()  # same NaN wrench, but the invalid flag changed
    assert not first.invalid and second.invalid
    now = [0.0]
    client._monotonic = lambda: now[0]  # noqa: SLF001
    client._sleep = lambda s: now.__setitem__(0, now[0] + s)  # noqa: SLF001
    with pytest.raises(TimeoutError):
        client.read()  # the repeated frame is not a new sample


def test_sleep_is_bounded_by_timeout_and_stop_cancels():
    import threading

    from robot_hardware.bota.stream import ReadCancelled

    now = [0.0]
    slept = []

    def sleep(s):
        slept.append(s)
        now[0] += s

    cfg = BotaConfig(interface="eth0", poll_sleep_us=10_000, sample_timeout_s=0.025)
    client = BotaClient(FakeDriver([frame()]), cfg, sleep=sleep, monotonic=lambda: now[0])
    client.read()
    with pytest.raises(TimeoutError):
        client.read()
    assert slept[-1] == pytest.approx(0.005)  # the last sleep is cut to the deadline
    assert sum(slept) == pytest.approx(0.025)
    stop = threading.Event()
    stop.set()
    with pytest.raises(ReadCancelled):
        client.read(stop)


def test_record_ctrl_c_gives_interrupted_and_restores_handler(tmp_path, monkeypatch):
    import os
    import signal

    from robot_hardware.bota import record as rec

    class Interrupting(FakeDriver):
        n = 0

        def read_frame(self) -> Any:
            self.n += 1
            if self.n == 5:
                os.kill(os.getpid(), signal.SIGINT)
            return frame(float(self.n) if self.n < 5 else 5.0, self.n)

    monkeypatch.setattr(
        rec,
        "connected_stream",
        lambda config: connected_stream(config, driver_factory=lambda _c: Interrupting([frame()])),
    )
    before = signal.getsignal(signal.SIGINT)
    summary = rec.record_stream(BotaConfig(interface="eth0"), tmp_path / "c.jsonl", duration_s=5.0)
    assert summary["status"] == "interrupted" and summary["samples"] >= 4
    assert signal.getsignal(signal.SIGINT) is before


def test_calibration_refuses_another_device():
    slave = FakeSlave()
    with pytest.raises(RuntimeError, match="nothing written"):
        sdo.check_identity(slave, "BFT-SENS-ECAT-M8", "SN000175")
    assert sdo.check_identity(slave, "BFT-SENS-ECAT-M8", "SN000174")["serial"] == 174
    assert slave.writes == []


def test_stdout_for_json_restores_fd1_and_leaks_nothing():
    import os

    from robot_hardware.bota.cli import _stdout_for_json

    def fds():
        return set(os.listdir("/proc/self/fd"))

    before_fd1 = os.fstat(1).st_ino
    before = fds()
    with pytest.raises(RuntimeError), _stdout_for_json() as out:
        out.write("")
        raise RuntimeError("inside")
    assert os.fstat(1).st_ino == before_fd1
    assert fds() == before


def test_cleanup_error_never_replaces_the_original_error(caplog):
    class Failing(FakeDriver):
        def deactivate(self):
            self.calls.append("deactivate")
            raise OSError("deactivate failed")

        def shutdown(self):
            self.calls.append("shutdown")
            return False

    driver = Failing([frame()])
    with (
        pytest.raises(ValueError, match="body") as info,
        connected_stream(BotaConfig(interface="eth0"), driver_factory=lambda _c: driver),
    ):
        raise ValueError("body")
    assert driver.calls[-2:] == ["deactivate", "shutdown"]
    assert any("deactivate failed" in note for note in info.value.__notes__)
    assert "failed shutdown" in caplog.text


def test_cleanup_error_is_raised_without_an_original_error():
    class Failing(FakeDriver):
        def deactivate(self):
            self.calls.append("deactivate")
            raise OSError("deactivate failed")

    driver = Failing([frame()])
    with (
        pytest.raises(OSError, match="deactivate failed"),
        connected_stream(BotaConfig(interface="eth0"), driver_factory=lambda _c: driver),
    ):
        pass
    assert driver.calls[-1] == "shutdown"


def test_stdout_restored_when_interrupted_during_teardown(monkeypatch):
    import os
    import sys

    from robot_hardware.bota.cli import _stdout_for_json

    class InterruptingStdout:
        def flush(self):
            raise KeyboardInterrupt

    before_fd1 = os.fstat(1).st_ino
    with pytest.raises(KeyboardInterrupt), _stdout_for_json():
        monkeypatch.setattr(sys, "stdout", InterruptingStdout())
    monkeypatch.undo()
    assert os.fstat(1).st_ino == before_fd1


def test_stop_set_during_a_poll_sleep_cancels_before_the_next_poll():
    import threading

    from robot_hardware.bota.stream import ReadCancelled

    stop = threading.Event()
    driver = FakeDriver([frame()])
    polls_at_stop = []

    def sleep(_s):
        stop.set()
        polls_at_stop.append(client.polls)

    client = BotaClient(driver, BotaConfig(interface="eth0"), sleep=sleep)
    client.read()
    with pytest.raises(ReadCancelled):
        client.read(stop)
    assert client.polls == polls_at_stop[0]  # no poll after the stop request


def test_change_seen_by_the_poll_after_the_deadline_is_returned():
    now = [0.0]
    frames = [frame(1.0), frame(2.0)]

    def sleep(_s):
        now[0] += 0.15  # the scheduler oversleeps past the 0.1 s deadline

    cfg = BotaConfig(interface="eth0", sample_timeout_s=0.1)
    client = BotaClient(FakeDriver(frames), cfg, sleep=sleep, monotonic=lambda: now[0])
    client.read()
    client._driver.frames = [frame(1.0), frame(2.0)]  # noqa: SLF001 - repeat, then change
    assert client.read().force[0] == 2.0


def test_config_rejects_malformed_serial_and_long_poll_sleep():
    with pytest.raises(ValueError, match="serial_number"):
        BotaConfig(interface="eth0", serial_number="SN00017x4")
    with pytest.raises(ValueError, match="poll_sleep_us"):
        BotaConfig(interface="eth0", poll_sleep_us=20_000)
    with pytest.raises(ValueError, match="not like"):
        sdo.check_identity(FakeSlave(), "BFT-SENS-ECAT-M8", "SN00017x4")


def test_record_reports_cleanup_failure_after_ctrl_c(tmp_path, monkeypatch):
    import os
    import signal

    from robot_hardware.bota import record as rec

    class InterruptThenFailClose(FakeDriver):
        n = 0

        def read_frame(self) -> Any:
            self.n += 1
            if self.n == 3:
                os.kill(os.getpid(), signal.SIGINT)
            return frame(float(min(self.n, 2)), self.n)  # unchanged at the stop: ReadCancelled

        def deactivate(self):
            self.calls.append("deactivate")
            raise OSError("deactivate failed")

    driver = InterruptThenFailClose([frame()])
    monkeypatch.setattr(
        rec,
        "connected_stream",
        lambda config: connected_stream(config, driver_factory=lambda _c: driver),
    )
    summary = rec.record_stream(
        BotaConfig(interface="eth0", sample_timeout_s=0.05), tmp_path / "c.jsonl", duration_s=5
    )
    assert summary["status"] == "error"
    assert summary["error"].startswith("stopped; ")
    assert "deactivate failed" in summary["error"]
    assert driver.calls[-1] == "shutdown"


def test_interrupt_while_logging_a_failed_step_still_shuts_down(monkeypatch):
    from robot_hardware.bota import stream as st

    class Quiet(FakeDriver):
        def deactivate(self):
            self.calls.append("deactivate")
            return False

    def interrupting_warning(*_a, **_k):
        raise KeyboardInterrupt

    monkeypatch.setattr(st._log, "warning", interrupting_warning)  # noqa: SLF001
    driver = Quiet([frame()])
    with (
        pytest.raises(ValueError, match="body") as info,
        connected_stream(BotaConfig(interface="eth0"), driver_factory=lambda _c: driver),
    ):
        raise ValueError("body")
    assert driver.calls[-1] == "shutdown"
    assert any("KeyboardInterrupt" in note for note in info.value.__notes__)
