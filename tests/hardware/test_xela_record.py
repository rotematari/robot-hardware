"""Recording must preserve received samples and derive honest range statistics."""

from __future__ import annotations

import importlib
import importlib.util
import json
import os
import signal
import threading
from contextlib import contextmanager
from dataclasses import replace

import numpy as np
import pytest

from robot_hardware.xela.stream import XelaConfig, XelaSensorFrame, XelaStreamFrame

pytestmark = pytest.mark.contract


def recorder():
    assert importlib.util.find_spec("robot_hardware.xela.record") is not None, "Recorder not implemented"
    return importlib.import_module("robot_hardware.xela.record")


def packet(seq=1, time=10.0):
    pads = (
        XelaSensorFrame(
            1,
            "uSPa11",
            1,
            time,
            np.array([[[100, 200, 300]]], dtype=np.uint16),
            calibrated=(-1.0, 2.0, 3.0),
            ups=(83.0,),
        ),
        XelaSensorFrame(
            2,
            "uSPa11",
            1,
            time,
            np.array([[[400, 500, 600]]], dtype=np.uint16),
            calibrated=(4.0, -5.0, 6.0),
        ),
    )
    return XelaStreamFrame(seq, time, "test", "routine", pads)


def install(monkeypatch, module, messages):
    closed = []

    class Client:
        def read(self):
            item = next(messages)
            if isinstance(item, BaseException):
                raise item
            return item

        def interrupt(self):
            pass

    @contextmanager
    def connect(config):
        try:
            yield Client()
        finally:
            closed.append(True)

    monkeypatch.setattr(module, "connected_stream", connect)
    return closed


def read_file(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


def test_all_pads_and_duplicate_broadcasts_are_recorded_with_signed_force_extrema(
    tmp_path, monkeypatch
):
    module = recorder()
    closed = install(monkeypatch, module, iter([packet(), packet(3), KeyboardInterrupt()]))
    path = tmp_path / "run.jsonl"
    result = module.record_stream(XelaConfig(), path, duration_s=60)
    records = read_file(path)
    samples = [r for r in records if r["record_type"] == "sample"]
    assert len(samples) == 2
    assert [s["index"] for s in samples[0]["sensors"]] == [1, 2]
    assert samples[0]["sensors"][0]["xyz"] == [[[100, 200, 300]]]
    assert samples[1]["receive_monotonic_ns"] >= samples[0]["receive_monotonic_ns"]
    assert result["status"] == "interrupted"
    assert result["sequence_gaps"] == 1
    assert result["sensors"]["1"]["repeated_timestamps"] == 1
    assert result["overall"]["raw_counts"]["max"] == [400, 500, 600]
    assert result["overall"]["calibrated_force_N"]["max"] == [4, 2, 6]
    assert result["overall"]["calibrated_force_N"]["min"] == [-1, -5, 3]
    assert result["overall"]["calibrated_force_N"]["max_abs"] == [4, 5, 6]
    assert records[-1]["record_type"] == "summary"
    assert closed == [True]


def test_single_sensor_selection_and_missing_calibration_never_fabricate_forces(
    tmp_path, monkeypatch
):
    module = recorder()
    p = packet()
    p = replace(p, sensors=(replace(p.sensors[0], calibrated=None), p.sensors[1]))
    install(monkeypatch, module, iter([p, KeyboardInterrupt()]))
    path = tmp_path / "one.jsonl"
    result = module.record_stream(XelaConfig(), path, duration_s=60, sensor=1)
    assert set(result["sensors"]) == {"1"}
    assert result["overall"]["calibrated_force_N"] is None
    assert len(read_file(path)[1]["sensors"]) == 1


def test_transport_failure_keeps_partial_data_and_error_summary(tmp_path, monkeypatch):
    module = recorder()
    closed = install(monkeypatch, module, iter([packet(), ConnectionError("lost stream")]))
    path = tmp_path / "partial.jsonl"
    result = module.record_stream(XelaConfig(), path, duration_s=60)
    assert result["status"] == "error"
    assert result["broadcasts"] == 1
    assert "lost stream" in result["error"]
    assert read_file(path)[-1]["status"] == "error"
    assert closed == [True]


def test_existing_recording_is_never_overwritten(tmp_path):
    module = recorder()
    path = tmp_path / "existing.jsonl"
    path.write_text("precious recording")
    with pytest.raises(FileExistsError):
        module.record_stream(XelaConfig(), path, duration_s=1)
    assert path.read_text() == "precious recording"


def test_absent_selected_pad_is_an_explicit_failure(tmp_path, monkeypatch):
    module = recorder()
    install(monkeypatch, module, iter([packet()]))
    result = module.record_stream(XelaConfig(), tmp_path / "absent.jsonl", duration_s=1, sensor=3)
    assert result["status"] == "error"
    assert "3" in result["error"]
    assert result["broadcasts"] == 0


def test_duration_interrupts_a_silent_reader(tmp_path, monkeypatch):
    module = recorder()
    interrupted = threading.Event()
    closed = []

    class Client:
        def read(self):
            assert interrupted.wait(2), "recording deadline did not interrupt reception"
            raise ConnectionError("interrupted read")

        def interrupt(self):
            interrupted.set()

    @contextmanager
    def connect(config):
        try:
            yield Client()
        finally:
            closed.append(True)

    monkeypatch.setattr(module, "connected_stream", connect)
    result = module.record_stream(XelaConfig(), tmp_path / "silent.jsonl", duration_s=0.03)
    assert result["status"] == "empty"
    assert result["broadcasts"] == 0
    assert closed == [True]


def test_bad_calibration_shape_is_preserved_but_excluded_from_force_statistics(
    tmp_path, monkeypatch
):
    module = recorder()
    p = packet()
    p = replace(p, sensors=(replace(p.sensors[0], calibrated=(1.0, 2.0)),))
    install(monkeypatch, module, iter([p, KeyboardInterrupt()]))
    path = tmp_path / "invalid-calibration.jsonl"
    result = module.record_stream(XelaConfig(), path, duration_s=1)
    assert result["overall"]["calibrated_force_N"] is None
    assert result["sensors"]["1"]["invalid_calibrated_frames"] == 1
    assert read_file(path)[1]["sensors"][0]["calibrated"] == [1.0, 2.0]


@pytest.mark.parametrize(
    "kwargs", [{"duration_s": 0}, {"duration_s": float("nan")}, {"duration_s": 1, "sensor": 0}]
)
def test_invalid_options_do_not_create_a_recording(tmp_path, kwargs):
    module = recorder()
    path = tmp_path / "bad.jsonl"
    with pytest.raises(ValueError):
        module.record_stream(XelaConfig(), path, **kwargs)
    assert not path.exists()


def test_record_cli_saves_all_pads_and_prints_maxima(tmp_path, monkeypatch, capsys):
    from robot_hardware.xela.cli import main

    module = recorder()
    install(monkeypatch, module, iter([packet(), KeyboardInterrupt()]))
    path = tmp_path / "cli.jsonl"
    assert main(["record", "--host", "127.0.0.1", "--output", str(path)]) == 0
    summary = json.loads(capsys.readouterr().out)
    assert summary["overall"]["calibrated_force_N"]["max"] == [4, 2, 6]
    assert path.exists()


def test_record_cli_returns_nonzero_on_partial_failure(tmp_path, monkeypatch, capsys):
    from robot_hardware.xela.cli import main

    module = recorder()
    install(monkeypatch, module, iter([packet(), ConnectionError("disconnected")]))
    assert main(["record", "--host", "127.0.0.1", "--output", str(tmp_path / "error.jsonl")]) == 1
    assert json.loads(capsys.readouterr().out)["status"] == "error"


def test_sigint_between_write_and_statistics_keeps_footer_consistent(tmp_path, monkeypatch):
    module = recorder()
    install(monkeypatch, module, iter([packet(), packet(2), KeyboardInterrupt()]))
    original = module._SensorStats.add
    sent = False

    def add(stats, sensor):
        nonlocal sent
        result = original(stats, sensor)
        if not sent:
            sent = True
            os.kill(os.getpid(), signal.SIGINT)
        return result

    monkeypatch.setattr(module._SensorStats, "add", add)
    path = tmp_path / "interrupted-stats.jsonl"
    result = module.record_stream(XelaConfig(), path, duration_s=1)
    assert result["status"] == "interrupted"
    assert result["broadcasts"] == 1
    assert result["overall"]["raw_counts"]["max"] == [400, 500, 600]
    assert result["overall"]["calibrated_force_N"]["max"] == [4, 2, 6]
    assert set(result["sensors"]) == {"1", "2"}


def test_transient_receive_timeout_does_not_lose_recovered_samples(tmp_path, monkeypatch):
    module = recorder()
    websocket = pytest.importorskip("websocket")
    install(
        monkeypatch,
        module,
        iter(
            [packet(), websocket.WebSocketTimeoutException("idle"), packet(2), KeyboardInterrupt()]
        ),
    )
    result = module.record_stream(XelaConfig(), tmp_path / "recovery.jsonl", duration_s=1)
    assert result["broadcasts"] == 2
    assert result["receive_timeouts"] == 1
    assert result["status"] == "interrupted"
