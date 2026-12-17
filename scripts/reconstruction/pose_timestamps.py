"""Conservative handling of repeated host receive timestamps in offline logs."""

from dataclasses import replace
from itertools import groupby, pairwise
import math


def coalesce(samples):
    """Keep the last valid pose per timestamp, or an invalid interpolation barrier.

    Never sort, extrapolate, or hide invalid tracking, identity changes or frame
    reversals inside a group. PoseTimeline still rejects regressing timestamps.
    """
    for _, values in groupby(samples, key=lambda m: m.received_monotonic_seconds):
        group = list(values)
        last = group[-1]
        if len(group) == 1:
            yield last
            continue
        valid = all(m.tracking_valid and m.reported_tracking_valid
                    and m.position_m is not None and m.quaternion_xyzw is not None
                    and all(map(math.isfinite, (*m.position_m, *m.quaternion_xyzw)))
                    and 1e-9 <= math.hypot(*m.quaternion_xyzw) < math.inf for m in group)
        continuous = all(a.rigid_body_id == b.rigid_body_id
                         and a.session_generation == b.session_generation
                         and a.frame_number < b.frame_number for a, b in pairwise(group))
        yield last if valid and continuous else replace(last, tracking_valid=False, reported_tracking_valid=False,
                                                        invalid_reason="ambiguous_duplicate_receive_time")
