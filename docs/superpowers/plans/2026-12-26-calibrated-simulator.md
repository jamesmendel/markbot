# Calibrated Simulator Implementation Plan

**Goal:** a simulator whose Loiter behaves like the real boat's, for tuning.
**Architecture:** ArduPilot 4.7.3 runs unmodified against `tools/boat.py`. The hull numbers move to `config/hull.json`, fitted from the pool log by `tools/identify.py`. The same equations are used for fitting and simulating.
**Tech stack:** Python, numpy, pymavlink, pytest; the live view is one plain HTML/WebGL page, no downloads.
**Spec:** [design](../specs/2026-12-26-calibrated-simulator-design.md)

Executed in the main session. No commits: the project is not a git repository.

## Tasks

- [x] **1. Physics** (`tools/boat.py`, `tests/test_boat.py`): `Hull.load(path=config/hull.json)`; motor dead band, lag, separate forward/reverse and left/right thrust; surge, sway and yaw inertia and drag; optional GPS wander sent to ArduPilot while `Boat.n/e` stay true. Changed while building: random pool push was replaced by the push recovered from each real hold. Tests: old behavior tests still pass; a step command reaches 63% thrust after one lag; pulses inside the dead band do nothing.
- [x] **2. Identification** (`tools/identify.py`, `tests/test_identify.py`): `read_run(log) -> Run`, `fit(run, windows) -> Hull`, `errors(hull, run, windows)`. Fit on some holds, report on the others, against the old guesses. Test: recovers known numbers from synthetic data.
- [x] **3. Loiter validation** (`tools/validate.py`, `./mb validate`): same measures from real holds and from simulated holds using the logged settings: distance from mark, swing period, turn rate, motor activity, current.
- [x] **4. Tuning** (`tools/experiment.py`): add a calibrated `pool` condition and swing measures; label wind and current as estimates.
- [x] **5. Live view and replay** (`tools/live.py`, `web/sim.html`, `./mb sim`, `./mb sim --replay LOG`).
- [x] **6. Verify and document:** `./mb test`, `./mb simtest`, browser check, `docs/software.md`.

## Review Focus
- Log with gaps between armed runs: windows must never span a gap.
- Output 1 is reversed on the boat but not in the simulator.
- Missing `config/hull.json`: clear fallback, not a crash.
- Settings that differ between the log and `config/`: validation must use the logged ones.
- Live view closed or reloaded: ArduPilot must not be left running after `./mb sim` stops.
