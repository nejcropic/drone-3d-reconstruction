import csv
import json
from pathlib import Path
from types import SimpleNamespace
import sys

import pytest

from scripts.reconstruction import offline_colmap

from scripts.reconstruction import process_orbit

from scripts.reconstruction import reconstruct
from scripts.reconstruction.pose_timestamps import coalesce
from drone_capture.models import OptiTrackMeasurement


def images(folder):
    folder.mkdir(parents=True)
    for i in range(10):
        (folder / f"{i:02}.jpg").write_bytes(f"fixture-{i}".encode())
    return folder


def write(path, data):
    path.write_text(json.dumps(data), encoding="utf-8")


def fake_stages(monkeypatch):
    calls = []

    def sparse(source, out, stride, *, intrinsics=None, holdout=None):
        calls.append("sparse")
        return {"source": str(source), "model": 0, "input": len(process_orbit.image_names(source)[::stride])}

    def dataset(source, model, out, *, holdout=None):
        calls.append("dataset")
        (out / "images").mkdir()
        for name in ("00.jpg", "02.jpg", "07.jpg"):
            (out / "images" / name).write_bytes((source / name).read_bytes())
        write(out / "transforms.json", {"frames": [{"file_path": f"images/{name}"}
              for name in ("00.jpg", "02.jpg", "07.jpg")], "train_filenames": ["images/00.jpg"],
              "val_filenames": ["images/02.jpg"], "test_filenames": ["images/07.jpg"]})
        return {"centers": {}, "model_path": str(model)}

    def execute(command, *, check):
        assert check
        calls.append(command[0])
        if command[0] == "ns-train":
            (Path(command[command.index("--output-dir") + 1]) / "config.yml").touch()
        if command[0] == "ns-export":
            (Path(command[-1]) / "splats.ply").touch()
        if command[0] == "ns-eval":
            write(Path(command[-1]), {"results": {"psnr": 24., "ssim": .8, "lpips": .2}})

    monkeypatch.setattr(offline_colmap, "sparse", sparse)
    monkeypatch.setattr(offline_colmap, "dataset", dataset)
    monkeypatch.setattr(reconstruct.subprocess, "run", execute)
    return calls


def test_basic_then_visual_reuses_stages(tmp_path, monkeypatch):
    source = images(tmp_path / "photos")
    work = tmp_path / "work"
    calls = fake_stages(monkeypatch)
    process_orbit.process(source, work, images_only=True)
    report = process_orbit.process(source, work, images_only=True, profile="visual")
    assert calls == ["sparse", "dataset", "ns-train", "ns-export", "ns-eval"]
    assert report["evaluate"]["test_images"] == 1 and report["evaluate"]["psnr"] == 24
    assert report["evaluate"]["split"] == "test"
    process_orbit.process(source, work, images_only=True, profile="visual")
    assert len(calls) == 5
    (source / "00.jpg").write_bytes(b"changed")
    with pytest.raises(ValueError, match="image set changed"):
        process_orbit.process(source, work, images_only=True)


def test_resume_after_external_failure(tmp_path, monkeypatch):
    source = images(tmp_path / "photos")
    work = tmp_path / "work"
    calls = fake_stages(monkeypatch)
    original = reconstruct.subprocess.run

    def fail(command, *, check):
        if command[0] == "ns-export":
            raise RuntimeError("no exporter")
        original(command, check=check)

    monkeypatch.setattr(reconstruct.subprocess, "run", fail)
    with pytest.raises(RuntimeError, match="no exporter"):
        process_orbit.process(source, work, images_only=True, profile="visual")
    assert process_orbit.load(work / "reconstruction/quality.json")["failure"]["stage"] == "gaussian"
    monkeypatch.setattr(reconstruct.subprocess, "run", original)
    report = process_orbit.process(source, work, images_only=True, profile="visual")
    assert "failure" not in report and calls.count("ns-train") == 1
    assert len(list((work / "reconstruction").glob("gaussian-failed-*"))) == 1


def physical(folder):
    analysis = folder / "analysis"
    names = process_orbit.image_names(images(analysis / "images"))
    with (analysis / "views.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("filename", "selected", "observed_monotonic_seconds"))
        writer.writerows((name, True, i / 10 if i != 0 else "") for i, name in enumerate(names))
        writer.writerow(("unused.jpg", False, 10.))
    model = analysis / "colmap/sparse/0"
    model.mkdir(parents=True)
    for name in ("images.bin", "cameras.bin", "points3D.bin"):
        (model / name).touch()
    write(analysis / "summary.json", {"assumed_delay_seconds": 0., "reconstruction": {
        "status": "registered", "source": "stale/path", "model": 0, "input": 10, "registered": 10}})
    return folder


def test_physical_reuses_existing_selection_and_model(tmp_path, monkeypatch):
    source = physical(tmp_path / "session")
    work = tmp_path / "work"
    calls = fake_stages(monkeypatch)
    report = process_orbit.process(source, work)
    assert calls == ["dataset"]
    assert Path(report["dataset"]["model_path"]) == source / "analysis/colmap/sparse/0"
    assert report["sparse"]["source"] == str(source / "analysis/images")
    with (work / "selected_frames.csv").open() as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == 9 and rows[0]["filename"] == "01.jpg"


def test_selection_regenerated_without_sparse(tmp_path, monkeypatch):
    source = tmp_path / "raw"
    source.mkdir()
    work = tmp_path / "work"
    calls = fake_stages(monkeypatch)

    def analyze(src, out, *, delay, select_only, strategy, calibration):
        assert src == source and select_only and delay == .1 and strategy == "views" and calibration is None
        # Construct a selection as the real analyzer would.
        fixture = physical(tmp_path / "fixture") / "analysis"
        fixture.rename(out)
        write(out / "summary.json", {"assumed_delay_seconds": delay, "reconstruction": {"status": "not_requested"}})

    monkeypatch.setitem(sys.modules, "scripts.reconstruction.analyze_physical_orbit", SimpleNamespace(analyze=analyze))
    process_orbit.process(source, work, selection_delay=.1)
    assert calls == ["sparse", "dataset"]


def test_metric_preflight_and_exact_inputs(tmp_path, monkeypatch):
    source = physical(tmp_path / "session")
    work = tmp_path / "work"
    with pytest.raises(ValueError, match="explicit camera"):
        process_orbit.process(source, work, profile="metric")
    assert not work.exists()
    (source / "poses.csv").write_text("raw poses")
    cal = tmp_path / "cal.json"
    write(cal, {"relative_delay_seconds": .04, "translation_body_m": [0., 0., .01],
                "quaternion_body_from_camera_xyzw": [0., 0., 0., 1.]})
    # The runner analyzed this session with the same calibration, so its selection is reused.
    summary = source / "analysis/summary.json"
    write(summary, json.loads(summary.read_text()) | {
        "assumed_delay_seconds": .04, "calibration_sha256": process_orbit.fingerprint(cal)})
    calls = []

    def run(stage, args, report, out):
        calls.append(stage)
        if stage == "sync":
            assert args.coalesce_receive_times and not args.source_clock and args.relative_delay_seconds == .04
            assert args.frame_csv == work / "selected_frames.csv"
            assert args.pose_csv == source / "poses.csv"
        if stage == "export":
            assert args.bounds == [-1., -1., -1., 1., 1., 1.]
        if stage == "validate":
            assert args.size_m == [.12, .07, .04]
        return {"fixture": True}

    monkeypatch.setattr(reconstruct, "run", run)
    kwargs = dict(profile="metric", calibration=cal, bounds=[-1., -1., -1., 1., 1., 1.], size_m=[.12, .07, .04])
    with pytest.raises(FileNotFoundError, match="COLMAP"):
        process_orbit.process(source, work, colmap="no-such-colmap", **kwargs)
    assert not work.exists()
    kwargs["mesh_method"] = "stereo"
    process_orbit.process(source, work, **kwargs)
    assert calls == ["dataset", "sync", "align", "dense", "export", "validate"]
    (source / "poses.csv").write_text("changed poses")
    with pytest.raises(ValueError, match="Metric inputs changed"):
        process_orbit.process(source, work, **kwargs)


def test_external_mesh_and_camera_skip_dense_and_sync(tmp_path, monkeypatch):
    source = images(tmp_path / "photos")
    camera, mesh = tmp_path / "camera.csv", tmp_path / "mesh.ply"
    camera.touch()
    mesh.touch()
    calls = []
    monkeypatch.setattr(reconstruct, "run", lambda stage, args, report, out: calls.append(stage) or {})
    process_orbit.process(source, tmp_path / "work", profile="metric", images_only=True,
                          camera_csv=camera, mesh=mesh, bounds=[0, 0, 0, 1, 1, 1], size_m=[.1, .2, .3])
    assert calls == ["sparse", "dataset", "align", "export", "validate"]


def test_invalid_selection_rejected(tmp_path):
    source = physical(tmp_path / "session") / "analysis"
    with (source / "views.csv").open("a") as stream:
        stream.write("00.jpg,True,0.0\n")
    with pytest.raises(ValueError, match="Inconsistent"):
        process_orbit.selected_frames(source, tmp_path / "frames.csv")


def pose(frame, stamp, *, valid=True, session=1):
    return OptiTrackMeasurement(15, frame, 0., 1., 0., 0., 0., 0., 1., valid, valid, stamp, stamp, session)


@pytest.mark.parametrize("middle", [pose(2, 1., valid=False), pose(2, 1., session=2), pose(1, 1.)])
def test_duplicate_timestamp_preserves_invalid_barrier(middle):
    result = list(coalesce([pose(0, .9), pose(1, 1.), middle, pose(3, 1.), pose(4, 1.1)]))
    assert len(result) == 3 and not result[1].tracking_valid and not result[1].reported_tracking_valid
    assert result[1].frame_number == 3


def test_duplicate_timestamp_valid_group_and_reversal():
    assert [m.frame_number for m in coalesce([pose(1, 1.), pose(2, 1.), pose(3, 1.1)])] == [2, 3]
    assert [m.received_monotonic_seconds for m in coalesce([pose(1, 1.), pose(2, .9)])] == [1., .9]


def test_evaluation_no_test_split(tmp_path):
    dataset = tmp_path / "dataset"
    dataset.mkdir()
    write(dataset / "transforms.json", {"test_filenames": []})
    with pytest.raises(ValueError, match="No held-out"):
        reconstruct.run("evaluate", None, {}, tmp_path / "evaluate")


def test_training_iterations_recorded_and_reused(tmp_path, monkeypatch):
    source = images(tmp_path / "photos")
    work = tmp_path / "work"
    calls = fake_stages(monkeypatch)
    original = reconstruct.subprocess.run
    commands = []

    def execute(command, *, check):
        commands.append(command)
        original(command, check=check)

    monkeypatch.setattr(reconstruct.subprocess, "run", execute)
    report = process_orbit.process(source, work, images_only=True, profile="visual", train_iterations=1000)
    assert commands[0][-2:] == ["--max-num-iterations", "1000"]
    assert report["train"]["requested_iterations"] == 1000
    assert report["train"]["split_counts"] == {"train": 1, "val": 1, "test": 1}
    process_orbit.process(source, work, images_only=True, profile="visual")
    assert calls.count("ns-train") == 1
    with pytest.raises(ValueError, match="Training iterations changed"):
        process_orbit.process(source, work, images_only=True, profile="visual", train_iterations=2000)


@pytest.mark.parametrize("problem", ["missing", "overlap", "duplicate", "unknown", "unassigned", "outside"])
def test_visual_split_preflight(tmp_path, problem):
    folder = tmp_path / "dataset"
    folder.mkdir()
    names = ["train.jpg", "val.jpg", "test.jpg"]
    for name in names:
        (folder / name).touch()
    data = {"frames": [{"file_path": n} for n in names],
            **{f"{split}_filenames": [f"{split}.jpg"] for split in ("train", "val", "test")}}
    if problem == "missing":
        (folder / "test.jpg").unlink()
    elif problem == "overlap":
        data["test_filenames"] = ["train.jpg"]
    elif problem == "duplicate":
        data["test_filenames"] *= 2
    elif problem == "unknown":
        data["test_filenames"] = ["unknown.jpg"]
    elif problem == "unassigned":
        data["frames"].append({"file_path": "unused.jpg"})
    else:
        (tmp_path / "outside.jpg").touch()
        data["test_filenames"] = ["../outside.jpg"]
        data["frames"][-1]["file_path"] = "../outside.jpg"
    write(folder / "transforms.json", data)
    with pytest.raises(ValueError):
        reconstruct.validate_visual_dataset(folder)


def test_explicit_nerfstudio_directory(tmp_path, monkeypatch):
    seen = []
    monkeypatch.setattr(reconstruct.shutil, "which", lambda p: seen.append(p) or p + ".exe")
    assert reconstruct.nerfstudio_command("ns-train") == "ns-train"
    assert reconstruct.nerfstudio_command("ns-train", tmp_path) == str(tmp_path / "ns-train.exe")
    assert seen == [str(tmp_path / "ns-train")]
    monkeypatch.setattr(reconstruct.shutil, "which", lambda _: None)
    with pytest.raises(FileNotFoundError, match="ns-eval"):
        reconstruct.nerfstudio_command("ns-eval", tmp_path)


def test_calibration_strategy_and_holdout_reach_the_sparse_stage(tmp_path, monkeypatch):
    source = images(tmp_path / "photos")
    shared = tmp_path / "shared"
    shared.mkdir()
    (shared / "test.jpg").write_bytes(b"shared")
    cal = tmp_path / "cal.json"
    camera = dict(width=960, height=720, fx=920., fy=920., cx=480., cy=360., k1=0., k2=0., p1=0., p2=0.)
    write(cal, {"intrinsics": camera})
    fake_stages(monkeypatch)
    seen = {}

    def sparse(src, out, stride, *, intrinsics, holdout):
        seen.update(intrinsics=intrinsics, holdout=holdout)
        return {"source": str(src), "model": 0, "holdout": {"registered": ["test.jpg"]}}

    dataset = offline_colmap.dataset
    monkeypatch.setattr(offline_colmap, "sparse", sparse)
    monkeypatch.setattr(offline_colmap, "dataset", lambda s, m, o, *, holdout: seen.update(info=holdout) or dataset(s, m, o))
    work = tmp_path / "work"
    process_orbit.process(source, work, images_only=True, calibration=cal, holdout=shared)
    assert seen == {"intrinsics": camera, "holdout": shared, "info": {"registered": ["test.jpg"]}}
    (shared / "test.jpg").write_bytes(b"other")
    with pytest.raises(ValueError, match="selection changed"):
        process_orbit.process(source, work, images_only=True, calibration=cal, holdout=shared)


def test_calibration_of_another_body_or_clock(tmp_path):
    cal = tmp_path / "cal.json"
    values = {"relative_delay_seconds": .1, "translation_body_m": [0., 0., .01], "rigid_body_id": 15,
              "quaternion_body_from_camera_xyzw": [0., 0., 0., 1.], "pose_clock": "source"}
    write(cal, values)
    assert process_orbit.calibration_args(cal, 15)[-1] == "--source-clock"
    with pytest.raises(ValueError, match="rigid body 15"):
        process_orbit.calibration_args(cal, 3)
    write(cal, {k: v for k, v in values.items() if k != "translation_body_m"})
    with pytest.raises(ValueError, match="lacks translation_body_m"):
        process_orbit.calibration_args(cal, 15)


def test_failed_preparation_can_be_repeated_in_the_same_folder(tmp_path, monkeypatch):
    source = tmp_path / "raw"
    source.mkdir()
    work = tmp_path / "work"
    with pytest.raises(FileNotFoundError):
        process_orbit.process(source, work)
    assert not any(work.iterdir())
