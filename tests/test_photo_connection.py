from queue import Empty, Queue
import socket
from unittest.mock import Mock

from drone_capture.hardware._photo import _PhotoDriver, create_photo_backend


def test_real_native_handshake_and_shutdown_with_memory_transport(monkeypatch):
    """Exercise the real pinned library and worker hooks without network access."""
    import tellopy._internal.tello as native

    class MemorySocket:
        def __init__(self):
            self.incoming = Queue()
            self.requests = []
            self.timeout = 2
            self.closed = False

        def bind(self, address):
            self.address = address

        def settimeout(self, timeout):
            self.timeout = timeout

        def sendto(self, packet, target):
            packet = bytes(packet)
            if packet.startswith(b"conn_req:"):
                self.requests.append(packet)
                self.incoming.put((b"conn_ack:\x96\x17", target))
            return len(packet)

        def recvfrom(self, size):
            try:
                return self.incoming.get(timeout=self.timeout)
            except Empty as exc:
                raise socket.timeout() from exc

        def close(self):
            self.closed = True

    transport = MemorySocket()
    monkeypatch.setattr(native.socket, "socket", lambda *args: transport)
    backend = create_photo_backend(local_port=0)
    try:
        backend.tello_addr = ("127.0.0.1", 8889)
        backend.connect()
        backend.wait_for_connection(2)
        assert transport.requests == [b"conn_req:\x96\x17"]
    finally:
        backend.quit()
    assert not backend._receiver_thread.is_alive()
    assert transport.closed


def test_same_quality_is_not_sent_twice_when_starting_series():
    backend = Mock()
    with _PhotoDriver(backend_factory=lambda: backend) as drone:
        drone.set_photo_quality("high")
        drone.set_photo_quality("high")
    backend.send_packet_data.assert_called_once_with(0x0037, type=0x68, payload=b"\x01")


def test_connection_event_subscriptions_are_detached_and_ignore_other_senders():
    import tellopy
    from tellopy._internal import dispatcher

    class Backend:
        EVENT_CONNECTED = tellopy.Tello.EVENT_CONNECTED
        EVENT_DISCONNECTED = tellopy.Tello.EVENT_DISCONNECTED
        EVENT_FILE_RECEIVED = tellopy.Tello.EVENT_FILE_RECEIVED

        def __init__(self, fail_connect=False):
            self.events = []
            self.fail_connect = fail_connect
            self.quit_called = False

        def subscribe(self, event, callback):
            dispatcher.connect(callback, event)

        def unsubscribe(self, event, callback):
            dispatcher.disconnect(callback, event)

        def record_connection_event(self, label, **kwargs):
            self.events.append(label)

        def connect(self):
            if self.fail_connect:
                raise RuntimeError("connection failed")
        def wait_for_connection(self, timeout): pass
        def send_packet_data(self, *args, **kwargs): return True
        def quit(self): self.quit_called = True

    first, second = Backend(), Backend()
    first_driver, second_driver = (_PhotoDriver(backend_factory=lambda: first),
                                   _PhotoDriver(backend_factory=lambda: second))
    first_handler, second_handler = (first_driver._on_connection_event,
                                     second_driver._on_connection_event)
    with first_driver:
        with second_driver:
            dispatcher.send(tellopy.Tello.EVENT_CONNECTED, sender=second)
            assert second.events == ["connected"]
            assert first.events == []
        assert second_handler not in dispatcher.signals[tellopy.Tello.EVENT_CONNECTED]
        dispatcher.send(tellopy.Tello.EVENT_DISCONNECTED, sender=first)
        assert first.events == ["disconnected"]
    assert first_handler not in dispatcher.signals[tellopy.Tello.EVENT_CONNECTED]
    assert first_handler not in dispatcher.signals[tellopy.Tello.EVENT_DISCONNECTED]

    before = (first.events[:], second.events[:])
    dispatcher.send(tellopy.Tello.EVENT_CONNECTED, sender=second)
    assert (first.events, second.events) == before

    failing = Backend(fail_connect=True)
    failing_driver = _PhotoDriver(backend_factory=lambda: failing)
    failing_handler = failing_driver._on_connection_event
    try:
        with failing_driver:
            raise AssertionError("connection failure must prevent entry")
    except RuntimeError as exc:
        assert str(exc) == "connection failed"
    else:
        raise AssertionError("connection failure was not propagated")
    assert failing_handler not in dispatcher.signals[tellopy.Tello.EVENT_CONNECTED]
    assert failing_handler not in dispatcher.signals[tellopy.Tello.EVENT_DISCONNECTED]
    assert failing.quit_called
