import csv
import json

import pytest

from scripts.reconstruction.compare_workflows import compare, summarize


def fixture(folder, *, image=b"test image", evaluated=True):
    source = folder.parent / (folder.name + "-source")
    analysis = source / "analysis"
    analysis.mkdir(parents=True)
    (source / "result.json").write_text(json.dumps({"saved_frames": 500, "control_start": 1., "control_end": 5.}))
    (analysis / "summary.json").write_text(json.dumps({"synthetic": False, "position_rmse_m": .03,
                                                       "reference_completed": False, "landing_confirmed": True}))
    dataset = folder / "reconstruction/dataset"
    (dataset / "images").mkdir(parents=True)
    (dataset / "images/test.jpg").write_bytes(image)
    (dataset / "transforms.json").write_text(json.dumps({"test_filenames": ["images/test.jpg"]}))
    (folder / "workflow.json").write_text(json.dumps({"input": {"source": str(source), "images_only": False},
        "prepared": {"analysis": str(analysis), "image_names": ["a.jpg", "b.jpg"]}}))
    info = {"sparse": {"input": 2, "registered": 1, "points": 123}, "dataset": {}}
    if evaluated:
        info["evaluate"] = {"psnr": 24., "ssim": .8, "lpips": .2, "test_images": 1}
    else:
        info["failure"] = {"stage": "train", "error": "no GPU"}
    (folder / "reconstruction/quality.json").write_text(json.dumps(info))
    return folder


def test_comparison_preserves_units_partial_status_and_test_identity(tmp_path):
    a, b = fixture(tmp_path / "a"), fixture(tmp_path / "b", image=b"different")
    output = tmp_path / "report"
    report = compare([a, b], output)
    assert report["identical_test_image_sets"] is False
    row = report["workflows"][0]
    assert row["control_duration_s"] == 4 and row["registration_fraction"] == .5
    assert row["position_rmse_m"] == .03 and row["psnr_db"] == 24
    assert row["reference_completed"] is False and row["landing_confirmed"] is True
    assert row["alignment_rmse_m"] is None and row["collision_probe"] is None
    with (output / "comparison.csv").open() as stream:
        assert len(list(csv.DictReader(stream))) == 2
    assert json.loads((output / "comparison.json").read_text()) == report
    with pytest.raises(FileExistsError):
        compare([a, b], output)


def test_identical_and_unavailable_test_sets(tmp_path):
    a, b = fixture(tmp_path / "a"), fixture(tmp_path / "b")
    assert compare([a, b], tmp_path / "same")["identical_test_image_sets"] is True
    c = fixture(tmp_path / "c", evaluated=False)
    report = compare([a, c], tmp_path / "partial")
    assert report["identical_test_image_sets"] is None
    assert report["workflows"][1]["failed_stage"] == "train"
    assert report["workflows"][1]["psnr_db"] is None
    (b / "reconstruction/dataset/images/test.jpg").unlink()
    assert summarize(b)["test_set_sha256"] is None


def test_reject_duplicate_and_nested_report(tmp_path):
    a = fixture(tmp_path / "a")
    with pytest.raises(ValueError, match="distinct"):
        compare([a, a], tmp_path / "report")
    with pytest.raises(ValueError, match="separate"):
        compare([a], a / "report")
