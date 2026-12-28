"""The tuning page's radio side, against the real firmware."""
import pytest

from tests.sim_common import CURRENT, loitering, needs_simulator
from tools.sitl import MANUAL, Sim
from tools.tune import Tuner, load

pytestmark = needs_simulator
IDEA = {"LOIT_RADIUS": 0.3, "ATC_STR_RAT_I": 0, "ATC_STR_RAT_P": 0.35, "MOT_THR_MIN": 8}


def test_tune_while_holding(tmp_path):
    with Sim("tune", CURRENT, speedup=5) as sim:
        loitering(sim)
        t = Tuner(f"tcp:127.0.0.1:{5762 + 10 * sim.instance}", tmp_path / "original.param", tmp_path)
        t.thread.start()
        try:
            settle = lambda what, seconds=60: sim.wait(what, seconds, "the tuning page")
            settle(lambda: t.known() and t.hold is not None)
            before = dict(t.settings)
            sim.watch(25, lambda: None)
            # The page shows the truth: the firmware's mark, and the distance to it
            assert t.distance() < 3

            t.orders.put({"do": "send", "settings": IDEA})
            settle(lambda: t.note)
            assert t.note == "The boat has all 4 changes."
            sim.watch(25, lambda: None)
            actual = sim.get_params()
            assert all(actual[n] == pytest.approx(v) for n, v in IDEA.items())
            assert load(t.original) == pytest.approx({n: before[n] for n in IDEA})

            sim.handset(ch6=1000)
            settle(lambda: sim.mode == MANUAL and t.mode == MANUAL)
            assert len(t.holds) == 2 and sim.armed  # one result for each set of settings
            t.orders.put({"do": "send", "settings": {"LOIT_RADIUS": 1}})
            settle(lambda: "Nothing was sent" in t.note)
            t.orders.put({"do": "back"})
            settle(lambda: t.note == "The boat has all 4 changes.")
            actual = sim.get_params()
            assert all(actual[n] == pytest.approx(before[n]) for n in IDEA)
            assert sim.mode == MANUAL and sim.armed  # the page changed nothing else
        finally:
            t.stop.set()
            t.thread.join(10)
        assert t.file.with_suffix(".tlog").stat().st_size > 10000
