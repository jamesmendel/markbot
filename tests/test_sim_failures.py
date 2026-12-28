from tests.sim_common import CURRENT, needs_simulator, loitering
from tools.sitl import AUTO, HOLD, LOITER, MANUAL, RTL, Sim

pytestmark = needs_simulator


def assert_keeps_station(sim, seconds=60):
    sim.watch(15, lambda: None)
    n, e = sim.boat.n, sim.boat.e
    assert max(sim.watch(seconds, lambda: sim.distance(n, e))) < 8


def assert_drifts(sim, seconds=60):
    """Motors really stopped: the current carries the boat away."""
    n, e = sim.boat.n, sim.boat.e
    amps = sim.watch(seconds, lambda: sim.boat.amps)
    assert sim.distance(n, e) > 10
    assert max(amps[len(amps) // 4:]) < 1


def test_fence_breach_keeps_station():
    with Sim("fence", CURRENT) as sim:
        loitering(sim)
        sim.handset(ch6=1000)
        sim.wait(lambda: sim.mode == MANUAL, 10, "manual")
        sim.wait(lambda: sim.mode == LOITER, 400, "fence response")
        assert max(abs(sim.boat.n), abs(sim.boat.e)) > 55
        assert_keeps_station(sim)


def test_low_then_critical_battery():
    with Sim("battery", CURRENT) as sim:
        loitering(sim)
        sim.handset(ch6=1000)
        sim.wait(lambda: sim.mode == MANUAL, 10, "manual")
        sim.boat.volts = 12.0
        sim.wait(lambda: sim.mode == LOITER, 30, "low-battery loiter")
        assert_keeps_station(sim)
        sim.boat.volts = 11.5
        sim.wait(lambda: sim.mode == HOLD, 30, "critical-battery stop")
        assert_drifts(sim)


def test_lost_handset_returns_home():
    with Sim("handset", CURRENT) as sim:
        loitering(sim)
        sim.load_mission((40, 0), (-40, 0))
        sim.handset(ch6=2000)
        sim.wait(lambda: sim.mode == AUTO, 10, "auto")
        sim.set_param("SIM_RC_FAIL", 1)
        sim.wait(lambda: sim.mode == RTL, 20, "lost-handset response")
        assert_keeps_station(sim)


def test_emergency_stop_during_mission():
    with Sim("estop", CURRENT) as sim:
        loitering(sim)
        sim.load_mission((40, 0), (-40, 0))
        sim.handset(ch6=2000)
        sim.wait(lambda: sim.mode == AUTO and sim.boat.amps > 1, 30, "driving")
        sim.handset(ch7=2000)
        sim.wait(lambda: sim.boat.amps < 0.6, 2, "motors stopping")
        assert_drifts(sim)
