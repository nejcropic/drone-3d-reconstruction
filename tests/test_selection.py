import cv2
import numpy as np
import pytest

from drone_capture.analysis.selection import (SelectionSettings, frame_quality, missing_views, object_region,
                                              select_interval, select_views)

RNG = np.random.default_rng(3)
# Hard edges at several scales, like printed or real objects.
TEXTURE = sum(cv2.resize(RNG.integers(20, 80, (720 // n, 960 // n), np.uint8), (960, 720), interpolation=cv2.INTER_NEAREST)
              for n in (12, 24, 48)) + RNG.integers(0, 4, (720, 960), np.uint8)


def view(angle, sharpness=0.05, *, height=1.0, **values):
    return {"angle_deg": angle, "height_m": height, "relative_contrast_sharpness": sharpness, "frozen_rows": 0.0,
            "clipped_fraction": 0.0, "features_per_mpx": 2000.0, "object_in_view": True} | values


def test_quality_separates_blur_exposure_and_decoder_smear():
    sharp = frame_quality(TEXTURE)
    blurred = frame_quality(cv2.GaussianBlur(TEXTURE, (0, 0), 4))
    assert blurred["relative_contrast_sharpness"] < 0.5 * sharp["relative_contrast_sharpness"]
    # Darkening the same content must not look like blur.
    assert frame_quality(TEXTURE // 2)["relative_contrast_sharpness"] == pytest.approx(
        sharp["relative_contrast_sharpness"], rel=0.15)
    assert frame_quality(np.full_like(TEXTURE, 255))["clipped_fraction"] == 1
    smeared = TEXTURE.copy()
    smeared[200:] = smeared[200]
    assert sharp["frozen_rows"] < 0.01 < SelectionSettings().max_frozen_rows < frame_quality(smeared)["frozen_rows"]


def test_object_region_follows_the_bearing_and_rejects_an_object_outside_the_image():
    left, right = object_region((720, 960), bearing_error_deg=10, distance_m=0.6, radius_m=0.1)
    assert (left + right) / 2 == pytest.approx(480 + 921.6 * np.tan(np.radians(10)), abs=2)
    assert object_region((720, 960), bearing_error_deg=35) is None
    assert object_region((720, 960), bearing_error_deg=120) is None


def test_every_frame_gets_one_reason_and_the_sharpest_usable_view_wins():
    items = [view(a + d, 0.05 + d / 1000) for a in range(0, 360, 5) for d in (0.5, 1.5, 2.5)]
    items[2]["object_in_view"] = False
    items[5]["frozen_rows"] = 0.9
    items[8]["clipped_fraction"] = 0.8
    items[11]["features_per_mpx"] = 5
    items[14]["relative_contrast_sharpness"] = 0.01
    items.append(view(3, rejected="duplicate"))
    selected, settings = select_views(items)
    assert settings.view_step_deg == 5 and len(selected) == 72
    assert [items[k]["decision"] for k in (2, 5, 8, 11, 14, -1)] == [
        "object_out_of_view", "corrupted", "bad_exposure", "too_few_features", "blurred", "duplicate"]
    assert items[1]["decision"] == "selected" and items[17]["decision"] == "selected"
    assert all(item["decision"] for item in items)


def test_white_object_is_not_mistaken_for_overexposure():
    items = [view(a, clipped_fraction=0.45 + 0.05 * (a % 2)) for a in range(0, 360, 5)]
    items[7]["clipped_fraction"] = 0.9
    selected, _ = select_views(items)
    assert len(selected) == 71 and items[7]["decision"] == "bad_exposure"


def test_short_arc_is_resampled_until_neighbouring_images_overlap():
    selected, settings = select_views([view(40 + k / 4) for k in range(100)])
    assert len(selected) >= 24 and settings.view_step_deg < 5


def test_missing_views_report_height_span_and_reason_across_azimuth_zero():
    items = [view(a + 1, height=h, rejected="unreadable" if h == 1.2 and (a >= 340 or a < 10) else None)
             for h in (1.0, 1.2) for a in range(0, 360, 5) if not (h == 1.0 and 90 <= a < 120)]
    _, settings = select_views(items)
    low, high = missing_views(items, {0.8: 1.0, 1.0: 1.2}, settings)
    assert (low["start_deg"], low["span_deg"], low["reasons"]) == (90, 30, ["not_recorded"])
    assert (high["start_deg"], high["span_deg"], high["reasons"]) == (340, 30, ["unreadable"])
    assert (low["height_y_m"], high["height_y_m"]) == (0.8, 1.0)


def test_views_without_poses_and_interval_baseline_keep_recording_order():
    items = [view(None, 0.01 + (k % 10 == 4), height_m=None, frame=k) for k in range(360)]
    selected, _ = select_views(items)
    assert [i["frame"] for i in selected][:3] == [4, 14, 24] and len(selected) == 36
    items[0]["rejected"] = "unreadable"
    chosen = select_interval(items, 10)
    assert len(chosen) == 10 and chosen[0] is items[1] and items[0]["decision"] == "unreadable"
