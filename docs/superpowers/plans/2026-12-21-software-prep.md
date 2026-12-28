# Software Preparation Implementation Plan

**Goal:** Exercise the Mark Bot's settings and failure behavior in simulation before hardware testing.
**Architecture:** ArduPilot runs unmodified; `tools/boat.py` supplies physics over UDP; pytest scenarios drive it over MAVLink.
**Tech stack:** Python, uv, pymavlink, pytest, matplotlib, ArduPilot Rover 4.7.3.
**Spec:** [design](../specs/2026-12-21-software-prep-design.md)

Executed in the main session. No commits: the project is not a git repository.

- [x] **Python tools** — `tools/setup.py`, pinned and checksummed.
- [x] **Boat physics** — `tools/boat.py`: `Boat.step(left_pwm, right_pwm, dt)`, `serve()`. Tests: drifts with motors stopped, moves forward, turns the right way, stays at rest in still water.
- [x] **Settings** — `config/{markbot,hardware}.param`, `tools/params.py`: `load()`, `merge()`, `check()`. Tests: handoff mistakes are caught; our files pass; approved failure behavior is pinned.
- [x] **Log report** — `tools/report.py`: `read_log()`, `hold_segments()`, `summarize()`. Tests: known circle gives known radius; no hold; short log.
- [x] **Simulator** — add `simulator` step to setup, `tools/sitl.py`. Installed and run.
- [x] **Scenarios** — `tests/test_sim_*.py`: drive and hold, reposition, fence, low then critical battery, handset loss, emergency stop. All pass; four fail as expected with the handoff settings.
- [ ] **Hardware** — add `firmware` step, bench checklist in `docs/software.md`. Written; firmware not yet downloaded.

**Review focus:** log with no GPS fix; mission-end hold; battery critical while already loitering; emergency stop during Auto; stale simulator state between tests.
