# Project rules

- Reply in Slovenian. Write code, comments and docstrings in English. Briefly report changes, test results and unresolved issues.
- Start with [PROJECT_CONTEXT.md](PROJECT_CONTEXT.md). Read only the linked docs relevant to the task; commands are in [docs/UPORABA.md](docs/UPORABA.md).
- Fix the root cause with the smallest maintainable change. Follow existing conventions, remove superseded code, preserve public APIs unless asked otherwise, and measure before optimizing. Avoid unrelated refactors and new dependencies.
- Keep shared settings in `config.yaml` and preserve user values. Protect `_old/`, `data/`, `docs/reference/`, `.venv`, `.uv-cache`, and user moves and edits.
- Follow nested `AGENTS.md` files (for example `examples/AGENTS.md`) only when editing that directory.

## Commands

```bash
uv sync --locked                                   # Python 3.12+, run everything from the repo root
uv run --locked pytest -q tests/test_physical_orbit.py
uv run --locked pytest -q                          # full suite, ~30 s, no hardware
uv run --locked python -m scripts.flight.physical_orbit plan   # offline plan, safe to run
uv run --locked --with pycolmap==4.2.1 python -m scripts.reconstruction.process_orbit <session> <new-work-dir>
```

- Heavy optional packages (`pycolmap`, `trimesh`, `scipy`, `mujoco`) are added with `uv run --with`, never to `pyproject.toml`. Nerfstudio and CUDA COLMAP are external tools.
- Never run anything with `--fly`, `fly --physical`, `preflight --physical` or a menu option marked **(SDK LET)**: they connect to or fly the drone.
- Scripts that write results default to `data/` or `tmp/`; use a fresh `tmp/` directory for manual checks.

## Where things are

| Topic | File |
|---|---|
| Physical orbit entry point, limits, gains | `scripts/flight/physical_orbit.py` |
| Takeoff supervision and handoff | `src/drone_capture/flight/orbit_launch.py`, `launch_handoff.py` |
| Horizontal PD, flight volume, LAND projection, FB response fit | `src/drone_capture/flight/horizontal_hold_math.py` |
| OptiTrack feedback and LR/FB response matrix | `src/drone_capture/flight/optitrack_hold.py` |
| Tello SDK/native driver | `src/drone_capture/hardware/tello.py`, `_sdk.py`, `_photo.py` |
| Orbit path, missing arcs, visible band, adaptive speed | `src/drone_capture/flight/orbit_path.py` |
| Simulation of this aircraft with the real control callback | `scripts/simulation/physical_orbit_sim.py` |
| Camera calibration, image selection | `src/drone_capture/capture/calibration.py`, `src/drone_capture/analysis/selection.py` |
| Mesh methods and MuJoCo export | `scripts/reconstruction/mesh_methods.py`, `offline_mesh.py` |
| Evidence per requirement, lab procedure | `docs/PROJECT_READINESS.md`, `docs/LABORATORIJ.md` |
| Flight recording (CSV schema) | `src/drone_capture/flight/orbit_recording.py` |
| Test doubles for Tello and NatNet | `tests/test_tello.py` (`FakeTello`), `tests/conftest.py` |
| Latest physical evidence | `docs/lab/` (newest date first) |

## Layout

- `src/drone_capture/` is the library. Reusable flight logic belongs in `flight/`, hardware adapters in `hardware/`. Imports and constructors never connect to or fly the drone.
- `scripts/<flight|diagnostics|simulation|reconstruction>/` holds CLI entry points run as `python -m scripts.<dir>.<module>`. Do not put reusable code there; move it into the library when a second caller needs it.
- One-off studies do not stay in the repository after their result is documented.

## Documentation

- `README.md` stays short: what the repo is, status, how to run. `PROJECT_CONTEXT.md` holds the current state and open items only.
- Update technical docs in place (`docs/ARHITEKTURA.md`, `docs/VARNOST_LETENJA.md`, `docs/UPORABA.md`). Put dated lab results and flight analyses in `docs/lab/YYYY-MM-DD[_topic].md`. Do not append chronological logs or test counts elsewhere.
- Label every result as hardware measurement, offline analysis of recorded data, or simulation.
- Record user-visible changes in `CHANGELOG.md`.

## Experimental priorities

- Prefer the shortest functional, supervised acquisition path. Use real measurements to guide tuning. Simulation supports development and regression testing.
- Separate safety, tracking performance and image quality. Record errors, drops and partial outcomes for offline analysis. Poor accuracy or blur alone must not end a flight. Keep experiment-specific limits local and explain which physical risk each flight guard addresses.

## Tello and flight safety

- Before hardware-related changes, read and follow [flight safety](docs/VARNOST_LETENJA.md). Preserve bounded control, calibrated axes, a checked flight volume and object clearance, tracking and battery supervision, deadlines, operator abort, controlled landing on failure and protocol isolation. Never trigger emergency commands automatically.
- Keep `TelloDriver` in `src/drone_capture/hardware/tello.py` as the public Tello driver and protocol adapters private.
- Keep driver cleanup inside the Wi-Fi context. If landing is unconfirmed, keep the adapter, receiver and Wi-Fi active for operator recovery. Require physical landing confirmation even after SDK acknowledgement. Use one protocol per session; switching SDK/native requires a new session and drone restart.
- Simulate hardware in tests. Never connect to, energize or fly physical hardware during tests. Hardware validation requires explicit user authorization.

## Verification

- Python 3.12+, dependencies locked with uv. Run `uv run --locked pytest -q <relevant-test-path>` first, and `uv run --locked pytest -q` for shared behavior, public API, protocol, concurrency or flight safety changes.
- Cover edge cases, failures and regressions in pytest style. Never weaken tests to pass. Review the final diff and report only verification actually performed.

## Models and delegation

- Use one agent for straightforward or sequential work. Keep exploration, planning and review proportional to complexity and risk.
- When model selection is available, prefer Luna for routine work and testing-only tasks, Sol for nontrivial implementation, debugging or review, and Astra for complex architecture, difficult debugging or critical safety or concurrency reviews.
- Delegate only bounded, independent work with clear acceptance criteria. The primary agent owns architecture, integration and final verification.
