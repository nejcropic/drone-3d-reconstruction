"""Zagon brez drona in NatNet: prikaz popravkov, obnove sledenja in prekinitve."""

from drone_capture.flight.optitrack_hold import _PoseHold
from drone_capture.models import OptiTrackMeasurement, OptiTrackSampleState, OptiTrackSnapshot


def _simulated_pose(frame: int, now: float, x: float) -> OptiTrackSnapshot:
    measurement = OptiTrackMeasurement(
        rigid_body_id=15,
        frame_number=frame,
        x_m=x,
        y_m=1.0,
        z_m=0.0,
        qx=0.0,
        qy=0.0,
        qz=0.0,
        qw=1.0,
        tracking_valid=True,
        reported_tracking_valid=True,
        source_timestamp_seconds=now,
        received_monotonic_seconds=now,
        session_generation=0,
    )
    return OptiTrackSnapshot(OptiTrackSampleState.VALID, measurement, 0.0, frame)


def main() -> None:
    for name, positions in (
        ("Kratek izpad", (0.0, 0.04, None, 0.04, 0.04, 0.04)),
        ("Daljši izpad", (0.0, 0.04, None, None, None, None, None, None)),
    ):
        print(name)
        hold = _PoseHold(_simulated_pose(0, 0.0, 0.0))
        for frame, x in enumerate(positions):
            now = frame / 20
            snapshot = (_simulated_pose(frame, now, x) if x is not None else
                        OptiTrackSnapshot(OptiTrackSampleState.NO_DATA, None, None, frame))
            try:
                command = hold.step(snapshot, now=now)
            except TimeoutError as error:
                print(f"  {now:.2f} s  {error}")
                break
            print(f"  {now:.2f} s  {snapshot.state.value:7}  RC {command.channels}")


if __name__ == "__main__":
    main()
