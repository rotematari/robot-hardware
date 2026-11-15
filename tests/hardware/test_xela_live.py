"""Behavioral contracts for the bounded live-view acquisition path."""

from __future__ import annotations

import importlib
import importlib.util
import socket
import threading
import time
from contextlib import contextmanager

import numpy as np
import pytest

from robot_hardware.xela.stream import (
    XelaConfig,
    XelaSensorDropout,
    XelaSensorFrame,
    XelaStreamFrame,
)

pytestmark = pytest.mark.contract


def frame(sequence=1, stamp=1.0, value=100, indices=(1,)):
    return XelaStreamFrame(
        sequence,
        stamp,
        "test",
        "routine",
        tuple(
            XelaSensorFrame(
                i, "uSPa46", 24, stamp, np.full((4, 6, 3), value, dtype=np.uint16), ups=(83.0,)
            )
            for i in indices
        ),
    )


def live_module():
    spec = importlib.util.find_spec("robot_hardware.xela.live")
    assert spec is not None, "The live acquisition module is not implemented"
    return importlib.import_module("robot_hardware.xela.live")


def test_history_wrap_keeps_latest_samples_in_order_and_reports_overruns():
    store = live_module().LiveStore(history_s=10, capacity=3)
    for i in range(5):
        store.push(frame(i + 1, i + 1, 100 + i), now=float(i))
    view = store.view(1, (0, 0), now=4.0)
    np.testing.assert_array_equal(view.times, [2, 3, 4])
    np.testing.assert_array_equal(view.values[:, 0], [102, 103, 104])
    assert view.overruns == 2
    # Copies must not be changed by later receives or by a GUI consumer.
    view.values[:] = 0
    store.push(frame(6, 6, 105), now=5.0)
    np.testing.assert_array_equal(store.view(1, (0, 0), now=5).values[:, 0], [103, 104, 105])


def test_repeated_broadcasts_do_not_refresh_sensor_age_or_duplicate_history():
    store = live_module().LiveStore()
    store.push(frame(1), now=0.0)
    store.push(frame(2), now=1.0)
    view = store.view(1, (0, 0), now=1.5)
    assert len(view.times) == 1
    assert view.age_s == 1.5
    assert store.status(now=1.5).received == 2
    assert store.status(now=1.5).receive_age_s == 0.5


def test_history_expires_and_baseline_subtraction_is_signed():
    store = live_module().LiveStore(history_s=2, capacity=4)
    store.push(frame(value=60000), now=0.0)
    store.set_baseline(1)
    store.push(frame(2, 2, 100), now=3.0)
    view = store.view(1, (0, 0), now=3.0, delta=True)
    np.testing.assert_array_equal(view.times, [3])
    assert view.values[0, 0] == -59900
    assert view.xyz[0, 0, 2] == -59900
    assert view.overruns == 0
    assert len(store.view(1, (0, 0), now=6).times) == 0


def test_missing_pad_ages_independently_and_sequence_reset_is_not_a_huge_gap():
    store = live_module().LiveStore()
    store.push(frame(100, indices=(1, 2)), now=0.0)
    store.push(frame(103, 2, indices=(1,)), now=1.0)
    assert store.status(now=1).gaps == 2
    assert store.view(2, (0, 0), now=2).age_s == 2
    store.push(frame(1, 3), now=2.0)
    assert store.status(now=2).resets == 1
    assert store.status(now=2).gaps == 2


def test_layout_change_clears_incompatible_baseline_and_history():
    store = live_module().LiveStore()
    store.push(frame(), now=0)
    store.set_baseline(1)
    pad = XelaSensorFrame(1, "uSPa44", 16, 2, np.ones((4, 4, 3), dtype=np.uint16))
    store.push(XelaStreamFrame(2, 2, "test", "routine", (pad,)), now=1)
    view = store.view(1, (3, 3), now=1, delta=True)
    assert view.xyz.shape == (4, 4, 3)
    assert not view.has_baseline
    assert len(view.times) == 1


def wait_until(condition, timeout=2.0):
    deadline = time.monotonic() + timeout
    while not condition() and time.monotonic() < deadline:
        time.sleep(0.002)
    return condition()


def test_receiver_closes_transport_exposes_failure_and_reconnects(monkeypatch):
    live = live_module()
    closed = []

    class Client:
        def interrupt(self):
            pass

        def read(self):
            raise ValueError("bad sensor packet")

    @contextmanager
    def connect(config):
        try:
            yield Client()
        finally:
            closed.append(True)

    monkeypatch.setattr(live, "connected_stream", connect)
    receiver = live.Receiver(XelaConfig(), live.LiveStore(), retry_s=0.005)
    receiver.start()
    try:
        assert wait_until(lambda: len(closed) >= 3), "the receiver did not reconnect"
        assert receiver.is_alive()
        status = receiver.store.status()
        assert "bad sensor packet" in status.error
        assert not status.sensor_dropped
    finally:
        receiver.stop()
        receiver.join(timeout=2)
    assert not receiver.is_alive()


def test_receiver_recovers_when_the_server_comes_back(monkeypatch):
    live = live_module()
    attempts = 0

    class Client:
        def interrupt(self):
            pass

        def read(self):
            time.sleep(0.001)
            return frame(1, time.monotonic())

    @contextmanager
    def connect(config):
        nonlocal attempts
        attempts += 1
        if attempts < 3:
            raise ConnectionRefusedError("server unavailable")
        yield Client()

    monkeypatch.setattr(live, "connected_stream", connect)
    store = live.LiveStore()
    receiver = live.Receiver(XelaConfig(), store, retry_s=0.005)
    receiver.start()
    try:
        assert wait_until(lambda: store.status().received >= 1), "no data after the server returned"
        assert attempts == 3
        assert store.status().error is None
    finally:
        receiver.stop()
        receiver.join(timeout=2)
    assert not receiver.is_alive()


def test_receiver_rides_out_a_sensor_dropout_on_the_same_connection(monkeypatch):
    live = live_module()
    connections = 0
    dropping = threading.Event()
    dropping.set()

    class Client:
        def interrupt(self):
            pass

        def read(self):
            time.sleep(0.001)
            if dropping.is_set():
                raise XelaSensorDropout("sensor 1 dropped: xela_server reports no data from it")
            return frame(1, time.monotonic())

    @contextmanager
    def connect(config):
        nonlocal connections
        connections += 1
        yield Client()

    monkeypatch.setattr(live, "connected_stream", connect)
    store = live.LiveStore()
    receiver = live.Receiver(XelaConfig(), store, retry_s=0.005)
    receiver.start()
    try:
        assert wait_until(lambda: store.status().error is not None)
        status = store.status()
        assert status.sensor_dropped
        assert status.error == "sensor 1 dropped: xela_server reports no data from it"
        dropping.clear()
        assert wait_until(lambda: store.status().error is None), "the dropout did not clear"
        assert not store.status().sensor_dropped
        assert store.status().received >= 1
        assert connections == 1, "a sensor dropout must not drop the server connection"
    finally:
        receiver.stop()
        receiver.join(timeout=2)
    assert not receiver.is_alive()


def test_dropout_seen_while_stopping_is_not_reported_as_a_failure(monkeypatch):
    live = live_module()
    receivers = []

    class Client:
        def interrupt(self):
            pass

        def read(self):
            receivers[0].stop()
            raise XelaSensorDropout("sensor 1 dropped: xela_server reports no data from it")

    @contextmanager
    def connect(config):
        yield Client()

    monkeypatch.setattr(live, "connected_stream", connect)
    receiver = live.Receiver(XelaConfig(), live.LiveStore(), retry_s=0.005)
    receivers.append(receiver)
    receiver.start()
    receiver.join(timeout=2)
    assert not receiver.is_alive()
    assert receiver.store.status().error is None


def test_stop_ends_a_receiver_that_is_waiting_to_retry(monkeypatch):
    live = live_module()

    @contextmanager
    def connect(config):
        raise ConnectionRefusedError("server unavailable")
        yield

    monkeypatch.setattr(live, "connected_stream", connect)
    receiver = live.Receiver(XelaConfig(), live.LiveStore(), retry_s=30.0)
    receiver.start()
    assert wait_until(lambda: receiver.store.status().error is not None)
    receiver.stop()
    receiver.join(timeout=0.5)
    assert not receiver.is_alive(), "stop left the receiver sleeping until its next retry"


def test_receiver_keeps_reading_after_timeout_and_stops(monkeypatch):
    live = live_module()
    websocket = pytest.importorskip("websocket")
    calls = 0
    closed = []

    class Client:
        def interrupt(self):
            pass

        def read(self):
            nonlocal calls
            calls += 1
            if calls == 1:
                raise websocket.WebSocketTimeoutException("idle")
            time.sleep(0.001)
            return frame(calls, calls)

    @contextmanager
    def connect(config):
        try:
            yield Client()
        finally:
            closed.append(True)

    monkeypatch.setattr(live, "connected_stream", connect)
    store = live.LiveStore()
    receiver = live.Receiver(XelaConfig(), store)
    receiver.start()
    deadline = time.monotonic() + 2
    while store.status().received < 2 and time.monotonic() < deadline:
        time.sleep(0.005)
    receiver.stop()
    receiver.join(timeout=2)
    assert store.status().received >= 2
    assert not receiver.is_alive()
    assert closed == [True]
    assert store.status().error is None


def test_stop_interrupts_silent_peer_and_finishes_transport_cleanup(monkeypatch):
    """A peer that never sends data or acknowledges close must not strand the worker."""
    from robot_hardware.xela.stream import XelaClient

    live = live_module()
    websocket = pytest.importorskip("websocket")
    local, peer = socket.socketpair()
    transport = websocket.WebSocket()
    transport.sock = local
    transport.connected = True
    transport.settimeout(10)
    connected = threading.Event()

    @contextmanager
    def connect(config):
        try:
            connected.set()
            yield XelaClient(transport, config)
        finally:
            transport.close()

    monkeypatch.setattr(live, "connected_stream", connect)
    receiver = live.Receiver(XelaConfig(timeout_s=10), live.LiveStore())
    try:
        receiver.start()
        assert connected.wait(1)
        time.sleep(0.01)
        receiver.stop()
        receiver.join(timeout=0.5)
        assert not receiver.is_alive(), "stop left a receiver blocked on its silent peer"
        assert transport.sock is None
        assert receiver.store.status().error is None
    finally:
        peer.close()
        receiver.join(timeout=2)


def test_force_history_preserves_newtons_and_marks_missing_calibration():
    from dataclasses import replace

    store = live_module().LiveStore(capacity=3)
    for i in range(5):
        packet = frame(i + 1, i + 1)
        calibrated = tuple([0.1 * i, -0.2 * i, 1.5 * i] * 24) if i != 3 else None
        store.push(
            replace(packet, sensors=(replace(packet.sensors[0], calibrated=calibrated),)), now=i
        )
    store.set_baseline(1)
    view = store.view(1, (0, 0), now=4, force=True)
    np.testing.assert_allclose(view.xyz[0, 0], [0.4, -0.8, 6])
    np.testing.assert_allclose(view.values[[0, 2]], [[0.2, -0.4, 3], [0.4, -0.8, 6]])
    assert np.isnan(view.values[1]).all()
    assert view.has_force
    store.push(frame(6, 6), now=5)
    missing = store.view(1, (0, 0), now=5, force=True)
    assert not missing.has_force
    assert np.isnan(missing.xyz).all()
