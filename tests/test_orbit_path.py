import json
import math

import pytest
import yaml

from drone_capture.flight.orbit_path import AdaptiveSpeed, ring_waypoints, visible_band_m
from scripts.flight import physical_orbit as orbit
from scripts.simulation.physical_orbit_sim import OPTIONS, Plant, SimulatedFlight

RING = dict(center_xz_m=(1.0, -2.0), radius_m=0.6, height_y_m=0.8)


def azimuth(point):
    return math.degrees(math.atan2(point.z_m + 2.0, point.x_m - 1.0)) % 360


def travelled(points):
    return [(b - a + 180) % 360 - 180 for a, b in zip(map(azimuth, points), map(azimuth, points[1:]))]


@pytest.mark.parametrize("direction", [1, -1])
def test_every_height_gets_a_full_circle_and_changes_only_vertically(direction):
    points = ring_waypoints(RING | {"heights_y_m": [0.6, 0.9], "direction": direction}, 45)
    assert all(math.hypot(p.x_m - 1.0, p.z_m + 2.0) == pytest.approx(0.6) for p in points)
    steps = travelled(points)
    assert sum(steps) == pytest.approx(direction * 732)
    change = [i for i, (a, b) in enumerate(zip(points, points[1:])) if a.y_m != b.y_m]
    assert len(change) == 1 and steps[change[0]] == pytest.approx(0)
    assert sum(steps[:change[0]]) == pytest.approx(direction * 360)
    # The camera always looks at the axis.
    assert all(math.cos(math.radians(azimuth(p))) == pytest.approx(-p.look_x) for p in points)


@pytest.mark.parametrize("direction", [1, -1])
def test_recapture_covers_exactly_the_missing_arcs(direction):
    arcs = [dict(height_y_m=0.9, start_deg=350, span_deg=30), dict(height_y_m=0.6, start_deg=40, span_deg=20),
            dict(height_y_m=0.6, start_deg=100, span_deg=10)]
    points = ring_waypoints(RING | {"arcs": arcs, "direction": direction}, 30 if direction > 0 else 115)
    for arc in arcs:
        seen = [(azimuth(p) - arc["start_deg"] + 90) % 360 - 90 for p in points if p.y_m == arc["height_y_m"]]
        assert min(seen) <= 0.01 and max(seen) >= arc["span_deg"] - 0.01
    assert max(map(abs, travelled(points))) <= 3 + 1e-9
    assert sum(map(abs, travelled(points))) < 400


def test_arc_just_behind_the_aircraft_does_not_cost_a_circle():
    arc = dict(height_y_m=0.8, start_deg=10, span_deg=20)
    assert sum(map(abs, travelled(ring_waypoints(RING | {"arcs": [arc]}, 12)))) == pytest.approx(7 + 30)


def test_visible_band_of_the_tilted_camera():
    low, high = visible_band_m(0.85, 0.6)
    assert (low, high) == (pytest.approx(0.426, abs=0.005), pytest.approx(0.927, abs=0.005))


def test_adaptive_speed_slows_for_each_cause_and_respects_the_deadline():
    def settle(**values):
        speed = AdaptiveSpeed()
        for _ in range(200):
            scale = speed.update(0.05, **dict(error_m=0.02, yaw_error_deg=1, relative_sharpness=1.0) | values)
        return scale

    assert settle() == 1
    for cause in (dict(error_m=0.2), dict(yaw_error_deg=20), dict(relative_sharpness=0.2)):
        assert settle(**cause) == pytest.approx(0.4, abs=0.01)
    assert settle(error_m=0.2, required_scale=0.8) == pytest.approx(0.8)
    assert settle(relative_sharpness=None) == 1 and settle(required_scale=3) == 1


def fly(strategy="baseline", budget=300., plant=Plant(), **options):
    flight = SimulatedFlight(plant, options={"speed_m_s": 0.05} | options, strategy=strategy, budget=budget)
    flight.run()
    return flight


def test_control_flies_all_heights_and_a_recapture():
    flight = fly(heights_y_m=[0.7, 1.0], height_y_m=0.7)
    assert flight.result["reference_completed"] and abs(flight.result["measured_sweep_deg"]) >= 720
    heights = [r[8] for r in flight.rows if r[3] == "orbit"]
    assert min(heights) == pytest.approx(0.7, abs=0.05) and max(heights) == pytest.approx(1.0, abs=0.05)
    assert min(flight.radii()) > OPTIONS["object_radius_m"] + OPTIONS["clearance_m"]

    flight = fly(arcs=[dict(height_y_m=0.85, start_deg=90, span_deg=40)])
    assert flight.result["reference_completed"] and 60 < abs(flight.result["measured_sweep_deg"]) < 130


def test_adaptive_flight_slows_in_gusts_and_still_ends_in_time():
    # The orbit takes 124 s at the 3 deg/s yaw limit; a slowed reference must not run into the deadline.
    flight = fly("improved", budget=160., plant=Plant(gust=0.05))
    scales = [r[-2] for r in flight.rows]
    assert min(scales) < 0.95 and max(scales) == 1 and flight.result["reference_completed"]
    assert all(r[-2] == 1 for r in fly().rows)


@pytest.fixture
def config(tmp_path):
    path = tmp_path / "config.yaml"
    path.write_bytes((orbit.ROOT / "config.yaml").read_bytes())
    return path


def test_plan_heights_recapture_and_time(config, tmp_path):
    blocked = orbit.plan(config, heights=[0.85, 0.6])
    assert blocked["settings"]["heights_y_m"] == [0.6, 0.85] and "--heights" in blocked["flight_blocked"]
    with pytest.raises(ValueError, match="--heights"):
        orbit.plan(config, physical=True, heights=[0.6, 0.85])
    with pytest.raises(RuntimeError, match="outside_flight_volume"):
        orbit.plan(config, heights=[0.85, 1.6])
    summary = tmp_path / "summary.json"
    summary.write_text(json.dumps({"missing_views": [
        {"height_y_m": 0.85, "start_deg": 200.0, "span_deg": 40.0, "reasons": ["blurred"]}]}))
    plan = orbit.plan(config, physical=True, strategy="improved", recapture=summary)
    assert plan["launch_azimuth_deg"] == 200 and plan["orbit_seconds"] < 35 and plan["strategy"] == "improved"
    with pytest.raises(ValueError, match="does not belong"):
        orbit.plan(config, heights=[0.6], recapture=summary)
    summary.write_text(json.dumps({"missing_views": []}))
    with pytest.raises(ValueError, match="No views are missing"):
        orbit.plan(config, recapture=summary)


@pytest.mark.parametrize("heights", [[], [0.9, 0.6], ["0.6"], 0.8])
def test_invalid_configured_heights(config, heights):
    data = yaml.safe_load(config.read_text(encoding="utf-8"))
    data["physical_orbit"]["heights_y_m"] = heights
    config.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError, match="heights_y_m"):
        orbit.settings(config)
