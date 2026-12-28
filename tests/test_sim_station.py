from tests.sim_common import CURRENT, FENCE, needs_simulator, loitering
import pytest

from tools import params, report
from tools.sitl import AUTO, Sim, position

pytestmark = needs_simulator


def test_ardupilot_accepted_every_setting():
    with Sim("settings", CURRENT) as sim:
        actual = sim.get_params()
    for name, value in params.merge(params.SETS["sim"]).items():
        assert actual.get(name) == pytest.approx(value, abs=1e-3), name


def test_drives_to_mark_and_holds():
    with Sim("mission", CURRENT) as sim:
        sim.load_fence(*FENCE)
        sim.load_mission((30, 20))
        sim.arm()
        sim.handset(ch6=2000)
        sim.wait(lambda: sim.mode == AUTO, 10, "auto")
        sim.wait(lambda: sim.distance(30, 20) < 3, 180, "arrival")
        sim.watch(30, lambda: None)
        truth = sim.watch(180, lambda: sim.distance(30, 20))
        [path] = sim.logs()[-1:]
    assert max(truth) < 6
    target = tuple(x / 1e7 for x in position(30, 20))
    log = report.read_log(path)
    [segment] = report.hold_segments(log, 30, target)
    assert report.summarize(log, segment, target)["max_m"] == pytest.approx(max(truth), abs=1.5)


def test_repositions_from_shore_and_holds():
    with Sim("reposition", CURRENT) as sim:
        loitering(sim)
        sim.go_to(-25, 15)
        sim.wait(lambda: sim.distance(-25, 15) < 3, 180, "arrival")
        sim.watch(30, lambda: None)
        assert max(sim.watch(120, lambda: sim.distance(-25, 15))) < 6


def test_report_agrees_with_true_motion():
    with Sim("report", CURRENT) as sim:
        loitering(sim)
        sim.watch(90, lambda: None)
        [path] = sim.logs()[-1:]
    log = report.read_log(path)
    segments = report.hold_segments(log)
    assert segments
    assert report.summarize(log, segments[-1])["p95_m"] < 6
