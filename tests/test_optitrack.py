import csv
import struct
import threading
import time

import pytest

from drone_capture.config import load_optitrack_config
from drone_capture.hardware._natnet import OptiTrackTimeout, _NatNetAdapter
from drone_capture.hardware._vendor.natnet.NatNetClient import NatNetClient as VendorNatNetClient
from drone_capture.hardware._vendor.natnet import NatNetClient as natnet_module
from drone_capture.hardware.optitrack import OptiTrackDriver
from drone_capture.models import OptiTrackSampleState, OptiTrackSnapshot
from drone_capture.storage.optitrack import append_optitrack_measurement, open_optitrack_csv


def settings(**changes):
    values = {
        "server_address": "127.0.0.1", "client_address": "127.0.0.1",
        "command_port": 1510, "data_port": 1511,
        "multicast_address": "239.255.42.99", "use_multicast": False,
        "rigid_body_id": 1, "connect_timeout_seconds": 0.02,
        "stale_after_seconds": 0.05,
    }
    values.update(changes)
    return values


class FakeNatNetClient:
    def __init__(self, *, connected=False, run_result=True):
        self.connected_result = connected
        self.run_result = run_result
        self.shutdown_calls = 0
        self.rigid_body_listener = None
        self.new_frame_listener = None
        self.server_address = self.client_address = None
        self.multicast_address = None
        self.command_port = self.data_port = None

    def set_server_address(self, value):
        self.server_address = value

    def set_client_address(self, value):
        self.client_address = value

    def set_use_multicast(self, value):
        self.use_multicast = value

    def set_print_level(self, value):
        self.print_level = value

    def run(self):
        return self.run_result

    def connected(self):
        return self.connected_result

    def shutdown(self):
        self.shutdown_calls += 1


def test_constructor_is_offline_and_cleanup_is_idempotent():
    created = []

    class FakeAdapter:
        def __init__(self, _settings):
            created.append(self)
            self.connect_calls = 0
            self.close_calls = 0

        def connect(self):
            self.connect_calls += 1

        def close(self):
            self.close_calls += 1

        def latest_measurement(self):
            return None

        def latest_snapshot(self):
            raise AssertionError

    driver = OptiTrackDriver(_adapter_factory=FakeAdapter)
    assert created == []
    assert driver.latest_status.state is OptiTrackSampleState.NO_DATA
    driver.connect()
    assert created[0].connect_calls == 1
    driver.close()
    driver.close()
    assert created[0].close_calls == 1


def test_reconnect_closes_old_adapter_and_connects_fresh_adapter_with_same_settings():
    created = []

    class FakeAdapter:
        def __init__(self, config):
            self.settings = dict(config)
            self.close_calls = 0
            self.connect_calls = 0
            created.append(self)

        def connect(self):
            self.connect_calls += 1

        def close(self):
            self.close_calls += 1

        def latest_measurement(self):
            return None

        def latest_snapshot(self):
            raise AssertionError

    driver = OptiTrackDriver(rigid_body_id=7, _adapter_factory=FakeAdapter).connect()
    old = created[0]

    assert driver.reconnect() is driver
    assert old.close_calls == 1
    assert old.connect_calls == 1
    assert len(created) == 2
    assert created[1].settings == old.settings
    assert created[1].connect_calls == 1


def test_reconnect_failure_leaves_driver_disconnected_for_later_retry():
    created = []

    class FakeAdapter:
        def __init__(self, _config):
            self.close_calls = 0
            created.append(self)

        def connect(self):
            if len(created) == 2:
                raise OSError("offline")

        def close(self):
            self.close_calls += 1

        def latest_measurement(self):
            return None

        def latest_snapshot(self):
            raise AssertionError

    driver = OptiTrackDriver(_adapter_factory=FakeAdapter).connect()
    with pytest.raises(OSError, match="offline"):
        driver.reconnect()
    assert created[0].close_calls == 1
    assert driver.latest_measurement is None
    driver.reconnect()
    assert len(created) == 3


def test_reconnect_does_not_open_new_adapter_if_old_adapter_close_fails():
    created = []

    class FakeAdapter:
        def __init__(self, _config):
            created.append(self)
            self.close_calls = 0

        def connect(self):
            pass

        def close(self):
            self.close_calls += 1
            if len(created) == 1:
                raise OSError("shutdown failed")

    driver = OptiTrackDriver(_adapter_factory=FakeAdapter).connect()
    with pytest.raises(OSError, match="shutdown failed"):
        driver.reconnect()
    assert len(created) == 1
    assert driver.latest_measurement is None


def test_latest_status_discards_result_from_adapter_replaced_during_read():
    reading = threading.Event()
    resume = threading.Event()
    created = []

    class FakeAdapter:
        def __init__(self, _config):
            created.append(self)

        def connect(self):
            pass

        def close(self):
            pass

        def latest_snapshot(self):
            if self is created[0]:
                reading.set()
                assert resume.wait(1)
                return OptiTrackSnapshot(OptiTrackSampleState.VALID, object(), 0, 1)
            return OptiTrackSnapshot(OptiTrackSampleState.NO_DATA, None, None, 0)

    driver = OptiTrackDriver(_adapter_factory=FakeAdapter).connect()
    result = []
    reader = threading.Thread(target=lambda: result.append(driver.latest_status))
    reader.start()
    assert reading.wait(1)
    driver.reconnect()
    resume.set()
    reader.join(1)

    assert not reader.is_alive()
    assert result[0].state is OptiTrackSampleState.NO_DATA


def test_context_cleanup_runs_when_caller_is_interrupted():
    closed = []

    class FakeAdapter:
        def __init__(self, _settings):
            pass

        def connect(self):
            return None

        def close(self):
            closed.append(True)

    with pytest.raises(KeyboardInterrupt):
        with OptiTrackDriver(_adapter_factory=FakeAdapter):
            raise KeyboardInterrupt
    assert closed == [True]


def test_config_loads_natnet_options_and_validates_addresses(tmp_path):
    config = tmp_path / "config.yaml"
    config.write_text(
        "optitrack:\n"
        "  server_address: 10.0.0.20\n"
        "  client_address: 10.0.0.12\n"
        "  command_port: 1510\n"
        "  data_port: 1511\n"
        "  multicast_address: 239.255.42.99\n"
        "  use_multicast: false\n"
        "  rigid_body_id: 17\n"
        "  connect_timeout_seconds: 3\n"
        "  stale_after_seconds: 0.08\n",
        encoding="utf-8",
    )
    loaded = load_optitrack_config(config)
    assert loaded["server_address"] == "10.0.0.20"
    assert loaded["client_address"] == "10.0.0.12"
    assert loaded["rigid_body_id"] == 17
    assert loaded["stale_after_seconds"] == 0.08
    config.write_text("optitrack:\n  server_address: invalid\n", encoding="utf-8")
    with pytest.raises(ValueError, match="IPv4"):
        load_optitrack_config(config)


def test_yaml_defaults_match_offline_driver_settings(tmp_path):
    config = tmp_path / "config.yaml"
    config.write_text("optitrack:\n  user_note: lab\n", encoding="utf-8")
    assert load_optitrack_config(config) == OptiTrackDriver().session_metadata["settings"]


@pytest.mark.parametrize(("tracking_flag", "expected"), [(1, True), (0, False)])
def test_jans_actual_natnet_parser_calls_four_argument_rigid_listener(tracking_flag, expected):
    client = VendorNatNetClient()
    calls = []
    client.rigid_body_listener = lambda *args: calls.append(args)
    packet = struct.pack(
        "<I3f4fIfh", 1, 1.25, -2.5, 3.75, 0.1, 0.2, 0.3, 0.9,
        0, 0.0, tracking_flag,
    )
    consumed, rigid_body = client._NatNetClient__unpack_rigid_body(packet, 2, 6, 0)
    assert consumed == len(packet)
    assert len(calls) == 1
    assert len(calls[0]) == 4
    assert calls[0][0] == 1
    assert calls[0][1] == pytest.approx((1.25, -2.5, 3.75))
    assert calls[0][2] == pytest.approx((0.1, 0.2, 0.3, 0.9))
    assert calls[0][3] is expected
    assert rigid_body.tracking_valid is expected


@pytest.mark.parametrize(("use_multicast", "membership_count"), [(False, 0), (True, 1)])
def test_vendor_data_socket_uses_only_selected_transport(monkeypatch, use_multicast, membership_count):
    created = []

    class FakeSocket:
        def __init__(self, *_args):
            self.options = []
            self.bind_address = None
            created.append(self)

        def setsockopt(self, *args):
            self.options.append(args)

        def bind(self, address):
            self.bind_address = address

    monkeypatch.setattr(natnet_module.socket, "socket", FakeSocket)
    client = VendorNatNetClient()
    client.use_multicast = use_multicast
    client.local_ip_address = "127.0.0.1"
    sock = client._NatNetClient__create_data_socket(1511)
    memberships = [option for option in sock.options
                   if option[1] == natnet_module.socket.IP_ADD_MEMBERSHIP]
    assert len(memberships) == membership_count
    assert created == [sock]


def test_rigid_body_selection_and_raw_pose_values_are_preserved():
    client = FakeNatNetClient()
    adapter = _NatNetAdapter(settings(), client_factory=lambda: client)
    adapter._running = True
    adapter._on_rigid_body(2, (80, 90, 100), (1, 0, 0, 0), True)
    adapter._on_frame({"frame_number": 1, "timestamp": 0.125})
    assert adapter.latest_snapshot().state is OptiTrackSampleState.TRACKING_INVALID
    assert adapter.latest_measurement().invalid_reason == "rigid_body_not_present_in_frame"

    adapter._on_rigid_body(1, (1.25, -2.5, 3.75), (0.1, 0.2, 0.3, 0.9), True)
    adapter._on_frame({"frame_number": 2, "timestamp": 0.25})
    snapshot = adapter.wait_for_new_measurement(0.01)
    assert snapshot.state is OptiTrackSampleState.TRACKING_INVALID  # queued earlier missing frame
    snapshot = adapter.wait_for_new_measurement(0.01)
    m = snapshot.measurement
    assert snapshot.state is OptiTrackSampleState.VALID
    assert m.rigid_body_id == 1
    assert m.position_m == (1.25, -2.5, 3.75)
    assert m.quaternion_xyzw == (0.1, 0.2, 0.3, 0.9)
    assert m.source_timestamp_seconds == 0.25
    assert m.received_monotonic_seconds > 0
    adapter.close()


def test_invalid_tracking_and_nonfinite_pose_are_not_replaced_by_previous_pose():
    adapter = _NatNetAdapter(settings(), client_factory=FakeNatNetClient)
    adapter._on_rigid_body(1, (1, 2, 3), (0, 0, 0, 1), True)
    adapter._on_frame({"frame_number": 1, "timestamp": 1.0})
    valid = adapter.latest_measurement()
    adapter._on_rigid_body(1, (4, 5, 6), (0, 0, 0, 1), False)
    adapter._on_frame({"frame_number": 2, "timestamp": 1.01})
    invalid = adapter.latest_measurement()
    assert invalid.tracking_valid is False
    assert invalid.position_m == (4.0, 5.0, 6.0)
    assert invalid.invalid_reason == "tracking_flag_false"
    adapter._on_rigid_body(1, (float("nan"), 7, 8), (0, 0, 0, 1), True)
    adapter._on_frame({"frame_number": 3, "timestamp": 1.02})
    numeric_invalid = adapter.latest_measurement()
    assert numeric_invalid.tracking_valid is False
    assert numeric_invalid.position_m is None
    assert numeric_invalid.invalid_reason == "position_not_finite"
    assert adapter.latest_measurement() is not valid
    assert adapter.latest_snapshot().state is OptiTrackSampleState.TRACKING_INVALID
    adapter.close()


def test_duplicate_frames_are_ignored_and_restarted_source_timestamp_starts_new_session():
    adapter = _NatNetAdapter(settings(), client_factory=FakeNatNetClient)
    adapter._running = True
    for frame_number, timestamp in ((100, 10.0), (100, 10.0), (100, 0.0), (0, 0.0)):
        adapter._on_rigid_body(1, (frame_number, 0, 0), (0, 0, 0, 1), True)
        adapter._on_frame({"frame_number": frame_number, "timestamp": timestamp})
    first = adapter.wait_for_new_measurement(0.01)
    restarted = adapter.wait_for_new_measurement(0.01)
    counter_reset = adapter.wait_for_new_measurement(0.01)
    assert first.measurement.frame_number == 100
    assert restarted.measurement.frame_number == 100
    assert restarted.measurement.session_generation == 1
    assert counter_reset.measurement.frame_number == 0
    assert counter_reset.measurement.session_generation == 2
    assert adapter._generation == 3
    adapter.close()


def test_no_data_invalid_stale_and_wait_timeout_are_distinct():
    adapter = _NatNetAdapter(settings(stale_after_seconds=0.01), client_factory=FakeNatNetClient)
    adapter._running = True
    assert adapter.latest_snapshot().state is OptiTrackSampleState.NO_DATA
    with pytest.raises(OptiTrackTimeout) as caught:
        adapter.wait_for_new_measurement(0.01)
    assert caught.value.state is OptiTrackSampleState.NO_DATA

    adapter._on_rigid_body(1, (1, 2, 3), (0, 0, 0, 1), False)
    adapter._on_frame({"frame_number": 1, "timestamp": 1.0})
    assert adapter.wait_for_new_measurement(0.01).state is OptiTrackSampleState.TRACKING_INVALID
    time.sleep(0.02)
    assert adapter.latest_snapshot().state is OptiTrackSampleState.STALE
    with pytest.raises(OptiTrackTimeout) as caught:
        adapter.wait_for_new_measurement(0.01)
    assert caught.value.state is OptiTrackSampleState.STALE
    adapter.close()


def test_connect_timeout_closes_natnet_client_and_close_is_idempotent():
    client = FakeNatNetClient(connected=False)
    adapter = _NatNetAdapter(settings(connect_timeout_seconds=0.01), client_factory=lambda: client)
    with pytest.raises(TimeoutError, match="NAT_CONNECT"):
        adapter.connect()
    adapter.close()
    assert client.shutdown_calls == 1
    assert client.rigid_body_listener is None
    assert client.new_frame_listener is None


def test_natnet_connect_error_survives_shutdown_error():
    client = FakeNatNetClient(run_result=False)
    client.shutdown = lambda: (_ for _ in ()).throw(OSError("shutdown failed"))
    adapter = _NatNetAdapter(settings(), client_factory=lambda: client)
    with pytest.raises(OSError, match="UDP vtičnic"):
        adapter.connect()


def test_natnet_setup_error_survives_shutdown_error():
    client = FakeNatNetClient()

    def fail_setup(_address):
        raise ValueError("setup failed")

    client.set_server_address = fail_setup
    client.shutdown = lambda: (_ for _ in ()).throw(OSError("shutdown failed"))
    adapter = _NatNetAdapter(settings(), client_factory=lambda: client)
    with pytest.raises(ValueError, match="setup failed"):
        adapter.connect()


def test_driver_does_not_repeat_adapter_cleanup_after_connect_failure():
    class FailedAdapter:
        def __init__(self, _settings):
            self.close_calls = 0

        def connect(self):
            raise ValueError("connect failed")

        def close(self):
            self.close_calls += 1
            raise OSError("cleanup failed")

    created = []

    def factory(config):
        adapter = FailedAdapter(config)
        created.append(adapter)
        return adapter

    driver = OptiTrackDriver(_adapter_factory=factory)
    with pytest.raises(ValueError, match="connect failed"):
        driver.connect()
    assert created[0].close_calls == 0
    assert driver.latest_measurement is None


def test_csv_keeps_complete_rows_when_recording_is_interrupted(tmp_path):
    adapter = _NatNetAdapter(settings(), client_factory=FakeNatNetClient)
    adapter._on_rigid_body(1, (1, 2, 3), (0, 0, 0, 1), True)
    adapter._on_frame({"frame_number": 1, "timestamp": 1.0})
    valid = adapter.latest_snapshot()
    adapter._on_rigid_body(1, (4, 5, 6), (0, 0, 0, 1), False)
    adapter._on_frame({"frame_number": 2, "timestamp": 1.01})
    invalid = adapter.latest_snapshot()
    path = tmp_path / "measurements.csv"
    with pytest.raises(KeyboardInterrupt):
        with open_optitrack_csv(path) as (writer, stream):
            append_optitrack_measurement(writer, stream, valid.measurement, valid)
            append_optitrack_measurement(writer, stream, invalid.measurement, invalid)
            raise KeyboardInterrupt
    with path.open(encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == 2
    assert rows[0]["tracking_valid"] == "1"
    assert rows[0]["sample_state"] == "valid"
    assert rows[1]["tracking_valid"] == "0"
    assert rows[1]["invalid_reason"] == "tracking_flag_false"
    assert rows[0]["qw"] == "1.0"
    adapter.close()


def test_queue_overflow_is_bounded_and_reported_without_blocking_latest():
    adapter = _NatNetAdapter(settings(), client_factory=FakeNatNetClient)
    adapter._running = True
    for frame in range(4100):
        adapter._on_frame({"frame_number": frame})
    assert adapter.latest_snapshot().measurement.frame_number == 4099
    assert len(adapter._measurements) == 4096
    with pytest.raises(BufferError):
        adapter.wait_for_new_measurement(1)
    assert adapter.wait_for_new_measurement(1).measurement.frame_number == 4


def test_excess_source_delay_and_invalid_orientation_block_tracking(monkeypatch, clock):
    from drone_capture.hardware import _natnet

    monkeypatch.setattr(_natnet, "time", clock)
    adapter = _NatNetAdapter(settings(), client_factory=FakeNatNetClient)
    for frame, timestamp, qw, reason in [
        (0, 100, 1, None), (1, 100.01, 1, "source_timestamp_delayed"),
        (2, 100.2, 0, "quaternion_norm_invalid"), (3, 0, 1, None),
    ]:
        adapter._on_rigid_body(1, (0, 0, 0), (0, 0, 0, qw), True)
        adapter._on_frame({"frame_number": frame, "timestamp": timestamp})
        m = adapter.latest_measurement()
        assert m.invalid_reason == reason
        assert m.tracking_valid == (reason is None)
        clock.sleep(0.1)


def test_wait_discards_replaced_adapter():
    class Adapter:
        def __init__(self, _settings): pass
        def connect(self): pass
        def close(self): pass

        def wait_for_new_measurement(self, timeout):
            driver.reconnect()
            return object()

    driver = OptiTrackDriver(_adapter_factory=Adapter).connect()
    with pytest.raises(RuntimeError, match="zaprla"):
        driver.wait_for_new_measurement()


def test_reconnection_cannot_reuse_previous_session(monkeypatch):
    monkeypatch.setattr(_NatNetAdapter, "connect", lambda self: None)
    monkeypatch.setattr(_NatNetAdapter, "close", lambda self: None)
    with OptiTrackDriver() as driver:
        driver._adapter._on_frame({"frame_number": 10})
        driver._adapter._on_frame({"frame_number": 1})
        driver.reconnect()
        driver._adapter._on_frame({"frame_number": 20})
        assert driver.latest_measurement.session_generation == 2
