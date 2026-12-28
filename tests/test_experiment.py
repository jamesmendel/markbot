import numpy as np
import pytest

from tools.experiment import chop, overview, sweep
from tools.loiter import measure


def test_sweep_makes_every_combination():
    ideas = sweep(["LOIT_RADIUS=0.5,1", "atc_str_rat_ff=0.2,0.4,0.6"])
    assert len(ideas) == 6
    assert ideas["LOIT_RADIUS=1 ATC_STR_RAT_FF=0.4"] == {"LOIT_RADIUS": 1, "ATC_STR_RAT_FF": 0.4}


def test_sweep_explains_a_typo():
    with pytest.raises(SystemExit, match="LOIT_RADIUS"):
        sweep(["LOIT_RADIUS"])


def test_measure_finds_a_known_swing():
    t = np.arange(0, 160, 0.1)
    swing = np.radians(20) * np.sin(2 * np.pi * t / 8)
    m = measure(np.full(len(t), 0.5), swing, swing, -swing, np.ones(len(t)))
    assert m["period"] == pytest.approx(8, rel=0.05)
    assert m["turn"] == pytest.approx(20 / np.sqrt(2), rel=0.02)
    assert m["push"] == pytest.approx(0) and m["typical"] == 0.5


def test_overview_puts_the_better_idea_first_and_names_its_worst_case():
    base = dict.fromkeys(("typical", "worst", "turn", "jerk", "amps"), 1.0)
    better = {**base, "turn": .5, "amps": .5}
    results = {("baseline", "calm", 1): base, ("baseline", "wind", 1): base,
               ("a", "calm", 1): {**base, "worst": 1.5}, ("a", "wind", 1): base,
               ("b", "calm", 1): better, ("b", "wind", 1): {**better, "worst": 1.1}}
    lines = overview(results, {"baseline": {}, "a": {}, "b": {}}, ["calm", "wind"])
    assert [x[1] for x in lines] == ["b", "a"]
    assert lines[0][3] == pytest.approx(0.1) and lines[0][4] == "wind"


def test_chop_averages_to_nothing():
    rows = np.array(chop(1).rows)
    assert abs(rows.mean(axis=0)).max() < 0.5 and 3 < rows[:, 0].std() < 12
