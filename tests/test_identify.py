import numpy as np
import pytest

from tools.boat import Boat, Hull, Push
from tools.identify import STEP, STRETCH, Run, errors, fit, recover_push, stretches, without_gusts


def synthetic(hull, seconds=240, gap=None, push=None):
    """A run made by the simulator itself, so the right answer is known."""
    rng = np.random.default_rng(3)
    t = np.arange(0, seconds, STEP)
    knots = np.arange(0, seconds + 2, 1.5)
    left, right = (np.clip(np.interp(t, knots, rng.uniform(-.6, .7, len(knots))), -1, 1) for _ in "lr")
    b, rows = Boat(hull, push=push), []
    for l, r in zip(left, right):
        rows.append((b.yaw, b.yaw_rate, b.vn, b.ve, b.n, b.e, b.amps))
        b.step(1500 + 400 * l, 1500 + 400 * r, STEP)
    yaw, turn, vn, ve, n, e, amps = np.array(rows).T
    valid = np.ones(len(t), bool)
    if gap:
        valid[(t > gap[0]) & (t < gap[1])] = False
    return Run(t, left, right, np.unwrap(yaw), turn, vn, ve, n, e, amps,
               np.hypot(n, e), np.arctan2(-e, -n), valid, np.ones(len(t), bool), [])


TRUE = Hull(yaw_inertia=2.5, thrust=20, exponent=1.6, lag=0.25, drag_uu=25, drag_r=0.8,
            drag_rr=3.5, antenna=-0.2, mass_side=40, reverse=.7, deadband=.05)


def test_replay_matches_the_simulator():
    run = synthetic(TRUE, 60)
    e = errors(TRUE, run, stretches(run))
    assert e["turn_rate"] < 1.0 and e["speed"] < 0.01


def test_fit_recovers_a_known_boat():
    run = synthetic(TRUE)
    found = fit(run, stretches(run))
    assert errors(found, run, stretches(run))["turn_rate"] < 1.5
    assert found.lag == pytest.approx(0.25, abs=0.08)
    assert found.antenna == pytest.approx(-0.2, abs=0.05)
    ratio = lambda h: h.thrust / h.yaw_inertia
    assert ratio(found) == pytest.approx(ratio(TRUE), rel=0.15)


def test_stretches_never_cross_a_gap():
    run = synthetic(TRUE, 60, gap=(20, 30))
    for s in stretches(run):
        assert run.t[s] + STRETCH <= 20.05 or run.t[s] >= 29.95


def test_recovers_a_known_push():
    rows = [(2.0 if 100 <= k < 200 else 0.0, 0.0, 0.0) for k in range(600)]  # a 10 s gust
    run = synthetic(TRUE, 60, push=Push(rows))
    found = recover_push(TRUE, run)
    during, before = (run.t > 11) & (run.t < 19), run.t < 9
    assert found[0, during].mean() == pytest.approx(2.0, abs=0.15)
    assert abs(found[0, before]).mean() < 0.25 and abs(found[2]).mean() < 0.25


def test_calm_version_drops_gusts_but_keeps_the_background():
    rng = np.random.default_rng(0)
    rows = np.c_[rng.normal(0, .5, (600, 2)), np.zeros(600)]
    rows[200:300, 0] += 4
    calm = np.array(without_gusts(rows))
    assert abs(calm[220:280, 0].mean()) < 0.3
    assert calm[:150] == pytest.approx(rows[:150], abs=0.2)
