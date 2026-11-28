"""Native-photo timeout exceptions and transfer diagnostics."""


class PhotoCaptureTimeout(TimeoutError):
    def __init__(self, message: str, diagnostics: dict):
        super().__init__(message)
        self.diagnostics = dict(diagnostics)


class PhotoConnectionTimeout(PhotoCaptureTimeout):
    """Native Tello connection did not become ready before its connection timeout."""


def _photo_transfer_timeout(metrics, request_id, settings, started_ns, elapsed_seconds, waited_seconds):
    def seconds_from_start(timestamp):
        if timestamp is None:
            return None
        return (timestamp - started_ns) / 1_000_000_000

    def timed_packet(packet):
        return {**packet, "seconds_from_request_start": seconds_from_start(packet["time_ns"])}

    last_fragment = seconds_from_start(metrics.get("last_ns"))
    announcements = metrics.get("announcements", [])
    sizes = {item["announced_size_bytes"] for item in announcements
             if item.get("announced_size_bytes") is not None}
    announced_size = next(iter(sizes)) if len(sizes) == 1 else None
    total = metrics.get("packets")
    notification = metrics.get("file_notification_received")
    if total is not None and total > 0:
        failure_kind = "photo_transfer_incomplete"
        message = "JPEG prenos se je zacel, vendar se datoteka do timeouta ni dokoncala."
    elif notification is True:
        failure_kind = "file_announced_without_fragments"
        message = "Tello je objavil datoteko, vendar podatkovni fragmenti niso prispeli."
    elif notification is False:
        failure_kind = "photo_request_without_data"
        message = "Po zahtevi za fotografijo ni prispela objava datoteke ali podatkovni fragment."
    else:
        failure_kind = "photo_request_without_data_state_unknown"
        message = "Zahteva je potekla brez podatkov; stanje objave datoteke ni znano."
    outgoing = metrics.get("outgoing_photo_command")
    response = metrics.get("photo_command_response")
    receiver_alive = metrics.get("receiver_thread_alive")
    connection_events = [timed_packet(item) for item in metrics.get("connection_events") or []
                         if item.get("time_ns") is not None and item["time_ns"] >= started_ns]
    observations = []
    if metrics.get("telemetry_packets", 0):
        observations.append("telemetry_received_during_request")
    if metrics.get("valid_drone_packets") == 0:
        observations.append("no_valid_drone_packets_during_request")
    if receiver_alive is False:
        observations.append("receiver_thread_stopped")
    elif receiver_alive is None:
        observations.append("receiver_thread_liveness_unknown")
    if metrics.get("receiver_exception"):
        observations.append("receiver_thread_exception_observed")
    if outgoing and response is None:
        observations.append("photo_command_confirmation_not_observed_or_correlatable")
    if any(item.get("event") == "disconnected" for item in connection_events):
        observations.append("disconnect_event_observed")
    diagnostics = {
        "failure_kind": failure_kind, "phase": "photo_transfer", "request_id": request_id,
        "settings": settings, "elapsed_seconds": elapsed_seconds,
        "waited_seconds": waited_seconds,
        "file_notification_received": notification,
        "file_size_notifications": metrics.get("file_size_notifications"),
        "announced_file_size_bytes": announced_size, "announcements": announcements,
        "first_fragment_seconds": seconds_from_start(metrics.get("first_ns")),
        "last_fragment_seconds": last_fragment,
        "last_fragment_before_timeout_seconds": (
            max(0.0, elapsed_seconds - last_fragment) if last_fragment is not None else None),
        "total_fragments": total,
        "duplicate_fragments": metrics.get("duplicate_fragments", metrics.get("duplicates")),
        "unique_received_bytes": metrics.get("unique_received_bytes"),
        "missing_fragments": None, "missing_bytes": None,
        "missing_data_reason": "TelloPy ne izpostavi zanesljivega seznama manjkajocih bajtnih obmocij.",
        "previous_file_completion": metrics.get("previous_file_completion"),
        "outgoing_photo_command": timed_packet(outgoing) if outgoing else None,
        "photo_command_response": timed_packet(response) if response else None,
        "photo_command_confirmation": (
            "correlated_packet_observed_status_unknown" if response
            else "not_observed_or_not_correlatable"),
        "received_network_packets": metrics.get("received_packets"),
        "valid_drone_packets": metrics.get("valid_drone_packets"),
        "packet_validity_meaning": "TelloPy parser accepted packet; UDP peer identity is not independently verified.",
        "last_packet_seconds": seconds_from_start(metrics.get("last_packet_ns")),
        "telemetry_packets": metrics.get("telemetry_packets"),
        "last_telemetry_seconds": seconds_from_start(metrics.get("last_telemetry_ns")),
        "receiver_thread_started": metrics.get("receiver_thread_started"),
        "receiver_thread_alive_at_timeout": receiver_alive,
        "receiver_exception": metrics.get("receiver_exception"),
        "connection_events_during_request": connection_events,
        "observations": observations,
    }
    return PhotoCaptureTimeout(message, diagnostics)
