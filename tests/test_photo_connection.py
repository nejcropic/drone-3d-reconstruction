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
