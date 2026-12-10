"""Time-limited passive NatNet recording with incremental CSV persistence."""

from datetime import datetime, timezone
import logging
from math import dist
from pathlib import Path
import time

from drone_capture.config import load_optitrack_config
from drone_capture.hardware.optitrack import OptiTrackDriver, OptiTrackTimeout
from drone_capture.logging_config import configure_logging
from drone_capture.storage.optitrack import (
    append_optitrack_measurement,
    open_optitrack_csv,
    write_optitrack_metadata,
)

logger = logging.getLogger(__name__)
ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / "config.yaml"
RECORD_SECONDS = 30.0
WAIT_SLICE_SECONDS = 1.0
MOVEMENT_THRESHOLD_M = 0.05


def _max_displacement(positions):
    """Return the largest distance from the first valid position."""
    if len(positions) < 2:
        return None
    return max(dist(positions[0], position) for position in positions)


def _trajectory_figure(samples):
    """Plot timed Motive coordinates, with gaps at invalid samples."""
    import plotly.graph_objects as go

    times, positions = zip(*samples)
    x, y, z = zip(*(position if position is not None else (None, None, None)
                    for position in positions))
    figure = go.Figure(go.Scatter3d(
        x=x, y=y, z=z, customdata=times, name="Trajektorija",
        mode="lines+markers", marker={"size": 2}, connectgaps=False,
        hovertemplate="%{customdata:.2f} s<br>X %{x:.3f} m<br>Y %{y:.3f} m<br>Z %{z:.3f} m<extra></extra>",
    ))
    valid = [(elapsed, position) for elapsed, position in samples if position is not None]
    for label, (elapsed, (px, py, pz)) in (("Začetek", valid[0]), ("Konec", valid[-1])):
        figure.add_scatter3d(
            x=[px], y=[py], z=[pz], mode="markers", marker={"size": 6},
            name=label, hovertext=[f"{label} ({elapsed:.2f} s)"],
        )
    figure.update_layout(
        title="OptiTrack · izmerjena trajektorija",
        scene={
            "xaxis_title": "Motive X (m)", "yaxis_title": "Motive Y (m)",
            "zaxis_title": "Motive Z (m)", "aspectmode": "data",
            "camera": {"up": {"x": 0, "y": 1, "z": 0}},
        },
    )
    return figure


def main():
    settings = load_optitrack_config(CONFIG)
    output = ROOT / "data" / "optitrack" / f"session_{datetime.now():%Y%m%d_%H%M%S_%f}"
    output.mkdir(parents=True, exist_ok=False)
    metadata = {
        "started_at_utc": datetime.now(timezone.utc).isoformat(),
        "planned_duration_seconds": RECORD_SECONDS,
        "settings": settings,
        "coordinate_system": "Motive source axes; untransformed",
        "position_units": "metres",
        "quaternion_order": "qx,qy,qz,qw",
        "source_timestamp_semantics": "NatNet frame timestamp; not image exposure time",
        "csv": "measurements.csv",
        "hardware_validation": "not performed by this script invocation",
    }
    write_optitrack_metadata(output / "session.json", metadata)
    logger.info("NatNet snemanje %g s; mapa %s.", RECORD_SECONDS, output)
    last_state = None
    rows = 0
    positions = []
    trajectory = []
    start = time.monotonic()
    try:
        with OptiTrackDriver(**settings) as tracker:
            metadata.update(tracker.session_metadata)
            write_optitrack_metadata(output / "session.json", metadata)
            start = time.monotonic()
            deadline = start + RECORD_SECONDS
            with open_optitrack_csv(output / "measurements.csv") as (writer, stream):
                while time.monotonic() < deadline:
                    remaining = deadline - time.monotonic()
                    try:
                        snapshot = tracker.wait_for_new_measurement(
                            timeout=min(WAIT_SLICE_SECONDS, max(0.01, remaining)))
                    except OptiTrackTimeout as exc:
                        trajectory.append((time.monotonic() - start, None))
                        if exc.state != last_state:
                            logger.warning("NatNet stanje=%s; čakajo na nov okvir.", exc.state.value)
                            last_state = exc.state
                        continue
                    append_optitrack_measurement(writer, stream, snapshot.measurement, snapshot)
                    rows += 1
                    position = snapshot.measurement.position_m if snapshot.state.value == "valid" else None
                    trajectory.append((time.monotonic() - start, position))
                    if position is not None:
                        positions.append(position)
                    if snapshot.state != last_state:
                        log = logger.info if snapshot.state.value == "valid" else logger.warning
                        log("Sledenje: %s%s", snapshot.state.value,
                            (f" ({snapshot.measurement.invalid_reason})"
                             if snapshot.measurement.invalid_reason else ""))
                        last_state = snapshot.state
            metadata["recorded_measurements"] = rows
            metadata["recorded_duration_seconds"] = time.monotonic() - start
            metadata["ended_at_utc"] = datetime.now(timezone.utc).isoformat()
    except KeyboardInterrupt:
        metadata["interrupted"] = True
        logger.warning("Snemanje prekinjeno; že zapisane CSV vrstice ostanejo v mapi %s.", output)
    except Exception as exc:
        metadata["error"] = {"type": type(exc).__name__, "message": str(exc)}
        logger.exception("NatNet snemanje se je končalo z napako; delni CSV je ohranjen.")
        raise
    finally:
        displacement = _max_displacement(positions)
        metadata["valid_positions"] = len(positions)
        metadata["max_displacement_m"] = displacement
        metadata.setdefault("recorded_measurements", rows)
        metadata.setdefault("recorded_duration_seconds", time.monotonic() - start)
        metadata.setdefault("ended_at_utc", datetime.now(timezone.utc).isoformat())
        try:
            write_optitrack_metadata(output / "session.json", metadata)
        except Exception:
            logger.exception("Končnih metapodatkov seje ni bilo mogoče zapisati.")
    logger.info("Zapisano %d NatNet okvirjev: %s", rows, output / "measurements.csv")
    if displacement is None:
        logger.warning("OptiTrack: premika ni mogoče oceniti (%d veljavnih poz od %d okvirjev).",
                       len(positions), rows)
    else:
        result = "premik zaznan" if displacement >= MOVEMENT_THRESHOLD_M else "premik pod pragom"
        logger.info("OptiTrack: %s. Največji odmik %.1f cm, prag %.0f cm, veljavnih poz %d/%d.",
                    result, displacement * 100, MOVEMENT_THRESHOLD_M * 100, len(positions), rows)
    if positions:
        graph_path = output / "trajectory.html"
        try:
            _trajectory_figure(trajectory).write_html(graph_path, include_plotlyjs=True)
        except ModuleNotFoundError as exc:
            if exc.name != "plotly":
                raise
            logger.info("Za 3D graf zaženi snemalnik z uv run --locked --extra trajectory.")
        except Exception:
            logger.exception("3D grafa ni bilo mogoče zapisati.")
        else:
            logger.info("3D graf trajektorije: %s", graph_path)


if __name__ == "__main__":
    configure_logging()
    main()
