# Project rules

- Reply in Slovenian. Write code, comments and docstrings in English. Briefly report changes, test results and unresolved issues.
- Start with [PROJECT_CONTEXT.md](PROJECT_CONTEXT.md). Read only relevant linked docs and consult [README.md](README.md) for usage or setup. Use targeted searches and reuse findings. For behavior or architecture changes, update affected docs in place and keep technical detail there.
- Fix the root cause with the smallest maintainable change. Follow existing conventions, remove superseded code, preserve public APIs unless explicitly asked to change them, and measure before optimizing. Avoid unrelated refactors and unnecessary dependencies.
- Keep shared settings in `config.yaml` and preserve user values. Protect `_old/`, source documents, `data/`, `.venv`, `.uv-cache`, and user moves and edits. Change generated files only when required.
- Before modifying files in a subdirectory, follow any applicable
  nested AGENTS.md. Do not load unrelated nested instructions.

## Experimental priorities

- Prefer the shortest functional, supervised acquisition path. Reuse existing checks and avoid duplicate validation or extra layers. Use real measurements to guide tuning. Simulation supports development and regression testing. Perfect synthetic tracking is not a prerequisite for implementing hardware workflows.
- Separate safety, tracking performance and image quality. Record errors, drops and partial outcomes for offline analysis. Poor accuracy or blur alone must not end a flight. Keep experiment-specific limits local and explain which physical risk each flight guard addresses.

## Tello and flight safety

- Before hardware-related changes, read and follow [flight safety](docs/context/VARNOST_LETENJA.md). Preserve bounded control, calibrated axes, a checked flight volume and object clearance, tracking and battery supervision, deadlines, operator abort, controlled landing on failure and protocol isolation. Replace short-test restrictions only with justified limits for the actual experiment. Never trigger emergency commands automatically.
- Keep `TelloDriver` in `src/drone_capture/hardware/tello.py` as the public Tello driver and protocol adapters private. Imports and constructors must neither connect to nor fly the drone.
- Keep driver cleanup inside the Wi-Fi context. If landing is unconfirmed, keep the adapter, receiver and Wi-Fi active for operator recovery. Require physical landing confirmation for the orbit even after SDK acknowledgement. Use one protocol per session. Switching SDK/native requires a new session and drone restart.
- Simulate hardware in tests. Never connect to, energize or fly physical hardware during tests. Hardware validation requires explicit user authorization. Report simulated and hardware evidence separately.

## Verification

- For code changes, run `uv run --locked pytest -q <relevant-test-path>` first. Also run `uv run --locked pytest -q` for shared behavior, public API, protocol, concurrency or flight safety changes.
- Cover relevant edge cases, failures and regressions in pytest style. Never weaken tests to pass. Review the final diff and report only verification actually performed.

## Models and delegation

- Use one agent for straightforward or sequential work. Keep exploration, planning and review proportional to complexity and risk.
- When model selection is available, prefer Luna for routine work and use it exclusively for routine testing-only tasks. Use Sol for nontrivial implementation, debugging or review, and Astra when available for complex architecture, difficult debugging or critical safety or concurrency reviews. Escalate when complexity or failed attempts justify it. Prioritize correctness and safety over token savings.
- Delegate only bounded, independent work with clear acceptance criteria. Avoid recursive delegation, overlapping edits and duplicated work, including command-only delegation. Subagents report concise findings, file references, test results and open issues. The primary agent owns architecture, integration and final verification.
