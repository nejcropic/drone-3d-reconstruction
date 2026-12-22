"""Interactive launchers for the existing offline reconstruction commands."""

from datetime import datetime
import json
import math
from pathlib import Path
import subprocess
import sys

from drone_capture.config import load_reconstruction_config

CALIBRATION = "data/camera_calibration/calibration.json"
MESH_PACKAGES = ["trimesh", "scipy", "scikit-image", "xatlas", "coacd", "fast-simplification", "mujoco==3.3.7"]


class Cancelled(Exception):
    """Return to the parent menu without starting a command."""


def text(prompt, default="", *, optional=False):
    import questionary

    value = questionary.text(prompt, default=str(default)).ask()
    if value is None:
        raise Cancelled
    value = value.strip()
    if not value and not optional:
        raise ValueError("Obvezen podatek manjka.")
    return value


def select(prompt, choices):
    import questionary

    value = questionary.select(prompt, choices=list(choices)).ask()
    if value is None:
        raise Cancelled
    return value


def path_from(root, value):
    return (root / value.strip().strip('"')).resolve()


def new_output(root, prefix):
    return root / "tmp" / f"{prefix}-{datetime.now():%Y%m%d-%H%M%S-%f}"


def numbers(value, count):
    values = tuple(float(part) for part in value.split())
    if len(values) != count or not all(map(math.isfinite, values)):
        raise ValueError(f"Pričakovanih je {count} končnih števil, ločenih s presledki.")
    return list(map(str, values))


def formatted(values):
    return " ".join(map(str, values)) if values else ""


def reconstruction_command(root):
    """Collect explicit input parameters. No files are created by the menu."""
    work = path_from(root, text("Delovna mapa (nova ali obstoječi workflow)", new_output(root, "model")))
    manifest_path = work / "workflow.json"
    if manifest_path.is_file():
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        config = manifest["input"]
        source = Path(config["source"])
        images_only, stride = config["images_only"], config["stride"]
        delay, strategy = config["selection_delay_seconds"], config.get("strategy", "views")
        calibrated, shared_tests = config.get("calibration_sha256"), config.get("holdout_sha256")
        print(f"Nadaljevanje: {source}; stride={stride}; zakasnitev izbora={delay} s; izbira={strategy}")
    else:
        manifest = {}
        images_only = select("Vrsta vhoda", ["Fizični zajem", "Mapa fotografij"]) == "Mapa fotografij"
        source = path_from(root, text("Mapa fotografij" if images_only else "Mapa seje obleta"))
        stride = int(text("Uporabi vsako N-to sliko", "1"))
        strategies = {"Izboljšana – ostrina, pokritost, brez dvojnikov": "views",
                      "Osnovna – enakomeren razmik (baseline)": "interval"}
        strategy = "views" if images_only else strategies[select("Izbira slik", strategies)]
        delay, calibrated, shared_tests = 0., True, True
    if not source.is_dir() or stride < 1 or not math.isfinite(delay):
        raise ValueError("Neveljaven izvor, korak izbora ali zakasnitev.")
    # The manifest stores only hashes, so a resumed workflow asks for the same files again.
    calibration = ""
    if calibrated:
        default = root / CALIBRATION
        calibration = text("Kalibracija kamere – JSON (prazno = brez)", CALIBRATION if default.is_file() else "", optional=True)
    if not manifest and not images_only and not calibration:
        delay = float(text("Zakasnitev videa za izbor (s; 0 = predpostavka)", "0"))
    profiles = {"Osnovni – COLMAP in dataset": "basic", "Vizualni – Gaussian splatting": "visual",
                "Metrični – mesh in MuJoCo": "metric", "Celoten – oba modela": "full"}
    profile = profiles[select("Profil rekonstrukcije", profiles)]
    args = ["-m", "scripts.reconstruction.process_orbit", str(source), str(work), "--profile", profile,
            "--stride", str(stride), "--strategy", strategy]
    if calibration:
        args += ["--calibration", str(path_from(root, calibration))]
    if manifest or not calibration:
        args += ["--selection-delay", str(delay)]
    if images_only:
        args.append("--images-only")
    holdout = text("Mapa skupnih testnih slik (prazno = notranja delitev)", optional=True) if shared_tests else ""
    if holdout:
        args += ["--holdout", str(path_from(root, holdout))]
    packages = ["pycolmap==4.2.1"]
    if profile in ("visual", "full"):
        previous = manifest.get("visual", {}).get("train_iterations")
        iterations = text("Iteracije učenja (npr. 1000 za preizkus; prazno = privzeto)",
                          previous if previous is not None else "", optional=True)
        if iterations:
            count = int(iterations)
            if count <= 0:
                raise ValueError("Število iteracij mora biti pozitivno.")
            args += ["--train-iterations", str(count)]
    if profile in ("metric", "full"):
        metric = manifest.get("metric", {})
        if images_only or not calibration:
            args += ["--camera-csv", str(path_from(root, text("Metrične poze kamere – CSV", metric.get("camera_csv") or "")))]
        args += ["--bounds", *numbers(text("Izrez MuJoCo: xmin ymin zmin xmax ymax zmax (m)",
                                           formatted(metric.get("bounds"))), 6)]
        args += ["--size-m", *numbers(text("Izmerjene mere objekta: X Y Z (m)",
                                           formatted(metric.get("size_m"))), 3)]
        height = text("Višina objekta za popravek merila (m; prazno = merilo OptiTracka)",
                      metric.get("known_height_m") or "", optional=True)
        if height:
            args += ["--known-height-m", *numbers(height, 1)]
        mesh = text("Obstoječa mreža (prazno = metoda iz config.yaml)", metric.get("mesh") or "", optional=True)
        if mesh:
            args += ["--mesh", str(path_from(root, mesh))]
        packages += MESH_PACKAGES
    command = ["uv", "run", "--locked"]
    for package in packages:
        command += ["--with", package]
    return command + ["python", *args]


def reconstruction_menu(root):
    try:
        settings = load_reconstruction_config(root / "config.yaml")
        command = reconstruction_command(root)
    except Cancelled:
        return
    except (OSError, ValueError, KeyError) as error:
        print(f"Neveljavne nastavitve rekonstrukcije: {error}", file=sys.stderr)
        return
    print(f"Metoda mreže iz config.yaml: {settings['mesh_method']}. Vizualni profil potrebuje Nerfstudio.")
    subprocess.run(command, cwd=root, check=True)


def session_paths(root, prompt):
    value = text(prompt)
    paths = [path_from(root, part) for part in value.split(";") if part.strip()]
    if not paths or any(not path.is_dir() for path in paths):
        raise ValueError("Vnesi obstoječe mape, ločene s podpičjem.")
    return list(map(str, paths))


def comparison_menu(root, *, hold=False):
    try:
        paths = session_paths(root, "Mape sej (loči s podpičjem)" if hold else "Mape workflowov (loči s podpičjem)")
        if hold:
            args = ["-m", "scripts.diagnostics.analyze_hold_trials", *paths]
        else:
            output = path_from(root, text("Nova mapa primerjave", new_output(root, "comparison")))
            args = ["-m", "scripts.reconstruction.compare_workflows", *paths, "--output", str(output)]
    except Cancelled:
        return
    except ValueError as error:
        print(str(error), file=sys.stderr)
        return
    subprocess.run([sys.executable, *args], cwd=root, check=True)


def session_tool_menu(root, module, groups, output_label, output_name):
    """groups maps command options to prompts; an empty option passes the folders as positional arguments."""
    try:
        args = []
        for option, prompt in groups.items():
            args += [*([option] if option else []), *session_paths(root, prompt)]
        output = path_from(root, text(output_label, new_output(root, output_name)))
    except Cancelled:
        return
    except ValueError as error:
        print(str(error), file=sys.stderr)
        return
    subprocess.run([sys.executable, "-m", module, *args, "--output", str(output)], cwd=root, check=True)
