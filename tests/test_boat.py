import json
import math
import socket
import threading

import pytest

from tools.boat import MAGIC, PACKET, Boat, GpsWander, Hull, Push, Water, effort, serve


def run(boat, left, right, seconds, dt=0.02):
    for _ in range(int(seconds / dt)):
        boat.step(left, right, dt)
    return boat


def test_still_water_stays_put():
    b = run(Boat(), 1500, 1500, 60)
    assert (b.n, b.e, b.yaw) == (0, 0, 0)


def test_stopped_motors_drift_with_current():
    b = run(Boat(water=Water(current_e=0.3)), 1500, 1500, 60)
    assert b.e > 12 and b.ve == pytest.approx(0.3, abs=0.01)


def test_stopped_motors_drift_downwind():
    b = run(Boat(water=Water(wind_n=-5)), 1500, 1500, 60)
    assert b.n < -5


def test_forward_and_reverse():
    # Even thrusters: the real pair is uneven, so equal throttle curves
    assert run(Boat(Hull()), 1700, 1700, 20).n > 5
    assert run(Boat(Hull()), 1300, 1300, 20).n < -5


def test_more_left_thrust_turns_right():
    assert 0 < run(Boat(), 1650, 1500, 1).yaw < math.pi


def test_stop_signals():
    assert effort(0) == effort(1500) == effort(1520) == 0
    assert effort(1900) == effort(2200) == 1


def test_udp_exchange_and_resend():
    port = 19002
    threading.Thread(target=serve, args=(Boat(), port), daemon=True).start()
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.settimeout(0.5)
        pwm = [1700, 0, 1700] + [0] * 13
        for _ in range(10):
            s.sendto(PACKET.pack(MAGIC, 50, 1, *pwm), ("127.0.0.1", port))
            try:
                first = json.loads(s.recv(2048))
                break
            except (TimeoutError, ConnectionError):
                continue
        s.sendto(PACKET.pack(MAGIC, 50, 2, *pwm), ("127.0.0.1", port))
        second = json.loads(s.recv(2048))
        s.sendto(PACKET.pack(MAGIC, 50, 2, *pwm), ("127.0.0.1", port))
        resent = json.loads(s.recv(2048))
    assert first["timestamp"] == pytest.approx(0.02)
    assert second["timestamp"] == resent["timestamp"] == pytest.approx(0.04)
    assert second["velocity"][0] > 0


def test_thrust_builds_with_the_lag():
    b = Boat(Hull(lag=0.4))
    run(b, 1900, 1900, 0.4, dt=0.001)
    assert b.thrust[1] == pytest.approx(0.632 * b.hull.thrust, rel=0.01)


def test_pulses_inside_the_dead_band_do_nothing():
    b = run(Boat(Hull(deadband=0.1)), 1535, 1465, 10)
    assert (b.n, b.e, b.yaw) == (0, 0, 0)


def test_antenna_swings_around_the_hull_center():
    b = run(Boat(Hull(antenna=-0.3)), 1700, 1300, 1)
    assert b.yaw > 0 and b.ve < 0  # stern antenna moves left in a right turn


def test_changing_the_current_does_not_jerk_the_boat():
    b = run(Boat(), 1500, 1500, 1)
    b.water = Water(current_e=0.5)
    b.step(1500, 1500, 0.001)
    assert abs(b.ve) < 0.01


def test_gps_wander_leaves_the_true_position_alone():
    b = run(Boat(wander=GpsWander(0.3)), 1500, 1500, 60)
    assert (b.n, b.e) == (0, 0) and abs(b.gps_error[0]) > 0
    assert json.loads(b.message())["position"][0] == b.gps_error[0]


def test_missing_fit_falls_back_and_bad_fit_is_refused(tmp_path):
    assert Hull.load(tmp_path / "none.json") == Hull()
    bad = tmp_path / "bad.json"
    bad.write_text('{"hull": {"speling": 1}}')
    with pytest.raises(ValueError, match="speling"):
        Hull.load(bad)


def test_recorded_push_moves_the_boat_and_repeats():
    p = Push([(0, 0, 0), (2, 0, 0)], start=5)
    assert p.at(1) == (0, 0, 0) and p.at(5.1)[0] == pytest.approx(2) == p.at(5.3)[0]
    assert run(Boat(push=Push([(0, 3, 0)])), 1500, 1500, 10).e > 0.5
