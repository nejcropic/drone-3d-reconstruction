# Project rules

## Communication

- Reply in Slovenian. Write code, comments and docstrings in English.
- Keep changes focused and reports concise.
- Report changes, test results and unresolved issues.

## Context efficiency

- Use PROJECT_CONTEXT.md as the project index.
- Read only relevant linked documentation, including flight safety
  before hardware-related changes.
- Consult README.md when usage or setup is relevant.
- Use targeted searches to locate definitions, usages and dependencies.
- Do not reread unchanged files or repeatedly analyze unchanged code.
- Avoid unrelated files, full repository scans and excessive tool output.

## Engineering principles

- Prefer simple, readable and maintainable implementations.
- Solve the root cause with the smallest coherent change.
- Avoid overengineering, speculative abstractions and redundant checks.
- Follow existing architecture, naming and coding conventions.
- Preserve public APIs unless explicitly required to change them.
- Avoid unrelated refactoring and unnecessary dependencies.
- Remove obsolete code when replacing an implementation.
- Measure before optimizing; do not assume performance improvements.

## Project architecture

- Public API: hardware/tello.py:TelloDriver.
- Keep protocol adapters private.
- Examples: examples/drone and examples/capturing, without CLI/argv.
- Shared settings: config.yaml. Preserve existing user values.
- Imports and constructors must not connect to or fly the drone.
- Wi-Fi context must wrap drone cleanup.
- One protocol per session. SDK/native changes require a new session
  and drone restart.

## Flight safety

- Preserve flight limits, landing on failure and protocol-switch guards.
- Never weaken safety mechanisms to simplify implementation.
- Never automatically trigger emergency commands.
- Never connect to, energize or fly physical hardware during tests.
- Hardware validation requires explicit user authorization.
- Consult relevant flight safety documentation before hardware changes.
- Distinguish simulated tests from actual hardware evidence.

## File protection

- Preserve \_old/, source documents, data/, .venv and .uv-cache.
- Do not undo the user's file moves or unrelated modifications.
- Do not modify generated files unless required by the task.

## Testing and verification

- Use pytest. New tests must follow pytest style.
- Run targeted tests first:
  uv run --locked pytest -q <relevant-test-path>
- Run the full suite for shared behavior, public API, protocol,
  concurrency or flight safety changes:
  uv run --locked pytest -q
- Cover relevant edge cases, failures and regressions.
- Never weaken tests merely to make them pass.
- Never claim successful verification without executed tests.
- Review the final diff for correctness and unintended changes.

## Documentation

- Update PROJECT_CONTEXT.md, linked documentation and README.md
  where affected by behavioral or architectural changes.
- Replace stale facts instead of appending duplicates.
- Do not document obvious implementation details.
- Avoid unnecessary documentation changes.

## Model selection and delegation

- Prefer a single agent for small, straightforward or sequential tasks.
- Use Luna for routine implementation, targeted exploration,
  mechanical refactoring, tests and documentation.
- Use Sol for nontrivial implementation, debugging and code review.
- Use Astra for complex architecture, difficult debugging and
  critical safety or concurrency reviews when available.
- For routine testing-only tasks, use Luna exclusively.
- Escalate model capability when complexity or failed attempts justify it.
- The primary orchestrator owns architectural decisions, integration
  and final verification when delegation is used.
- Delegate only bounded, independent tasks with clear acceptance criteria.
- Avoid recursive delegation, overlapping edits and duplicate analysis.
- Subagents must return concise findings, file references,
  test results and unresolved issues.
- Do not spawn agents merely to run commands or repeat completed work.
- Prefer correctness and safety over minimizing token consumption.
