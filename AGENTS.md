# Project rules

- Reply in Slovenian. Keep changes focused.
- Read PROJECT_CONTEXT.md as the index; open only relevant linked docs (flight safety before hardware changes). README.md for usage. Do not reread unchanged files.
- Public API: hardware/tello.py:TelloDriver. Keep protocol adapters private.
- Examples: examples/drone and examples/capturing, no CLI/argv. Shared settings: config.yaml; preserve user values.
- Imports/constructors must not connect or fly. Wi-Fi context wraps drone cleanup.
- One protocol per session; SDK/native changes require a new session and drone restart.
- Preserve flight limits, landing on failure, and protocol-switch guards. Never auto-emergency or fly in tests.
- Preserve _old/, source documents, data/, .venv and .uv-cache. Do not undo the user's file moves.
- Distinguish simulated tests from hardware evidence; consult context before hardware changes.
- Use pytest for tests; new tests use pytest style. Run: uv run --locked pytest -q
- Update context/README when behavior changes; replace stale facts instead of appending duplicates.
- The primary orchestrator coordinates and reviews work. Use Luna for testing, review, documentation, and routine implementation; use Sol only for genuinely complex implementation. For testing-only tasks, use Luna exclusively.
