import csv

import pytest

from drone_capture.analysis.flight_metrics import flight_metrics


def test_metrics_cover_tracking_gaps_settling_and_saturation(tmp_path):
    fields = ("elapsed phase trajectory_time_s tracking_valid pose_age x y z yaw x_ref y_ref z_ref yaw_ref "
              "position_error_m yaw_error_deg battery_percent speed_scale").split()
    with (tmp_path / "flight.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fields)
        writer.writeheader()
        for i in range(100):
            error = 0.2 if i < 20 else 0.01
            row = dict(elapsed=10 + i * .1, phase="orbit" if i >= 50 else "hold", tracking_valid=str(i not in (60, 61)),
                       battery_percent=90 - i // 50)
            if i not in (60, 61):
                row.update(pose_age=.01, x=1 + error, y=1, z=0, yaw=0, x_ref=1, y_ref=1, z_ref=0, yaw_ref=0,
                           position_error_m=error, yaw_error_deg=-2, speed_scale=.5)
            writer.writerow(row)
    (tmp_path / "rc.csv").write_text("lr,fb,ud,yaw\n20,0,0,0\n10,-20,0,0\n")
    result = flight_metrics(tmp_path, rc_limit=20, center_xz=(0, 0))
    assert result["settling_time_s"] == pytest.approx(2.0)
    assert result["max_horizontal_error_after_settling_m"] == pytest.approx(.01)
    assert result["orbit_position_error_m"]["rmse"] == pytest.approx(.01)
    assert result["orbit_radial_error_m"]["max_abs"] == pytest.approx(.01)
    assert result["tracking_gaps"] == 1 and result["longest_tracking_gap_s"] == pytest.approx(.2)
    assert result["rc_saturated_fraction"] == {"lr": .5, "fb": .5, "ud": 0, "yaw": 0}
    assert result["battery_used_percent"] == 1 and result["mean_speed_scale"] == .5
    assert flight_metrics(tmp_path / "missing") == {"controlled_rows": 0}
