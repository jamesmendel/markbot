"""The tuning page's radio side, against a pretend boat."""
import time

import pytest
from pymavlink.dialects.v20 import ardupilotmega as m

from tools import tune
from tools.params import ROOT, load
from tools.sitl import LOITER, MANUAL

START = {**dict.fromkeys(tune.SETTINGS, 1.0), "LOIT_RADIUS": 0.5, "ATC_STR_RAT_I": 0.2,
         "ATC_STR_RAT_MAX": 45.0, "MOT_SLEWRATE": 30.0}


class Boat:
    """Answers like ArduPilot. deaf settings are never confirmed."""

    def __init__(self):
        self.has = {**START, "SERVO1_REVERSED": 1.0, "SERVO3_REVERSED": 0.0}
        self.deaf, self.sent, self.waiting, self.after = set(), [], [], None
        self.beats = 0
        self.mav, self.logfile = self, None

    def message(self, x):
        x._header = m.MAVLink_header(x.get_msgId(), srcSystem=1, srcComponent=1)
        self.waiting.append(x)

    def recv_match(self, **_):
        return self.waiting.pop(0) if self.waiting else time.sleep(0.01)

    def answer(self, name):
        self.message(m.MAVLink_param_value_message(name.encode(), self.has[name], 9, 1, 0))

    def heartbeat_send(self, kind, *_):
        assert kind == m.MAV_TYPE_GCS
        self.beats += 1

    def param_request_read_send(self, system, component, name, index):
        self.answer(name.decode())

    def command_long_send(self, system, component, command, *_):
        assert command == m.MAV_CMD_SET_MESSAGE_INTERVAL

    def param_set_send(self, system, component, name, value, kind):
        name = name.decode()
        self.sent.append((name, value))
        if name not in self.deaf:
            self.has[name] = value
            self.answer(name)
        if self.after:
            self.after()

    def state(self, mode, armed=True):
        self.message(m.MAVLink_heartbeat_message(11, 3, 128 * armed, mode, 4, 3))


@pytest.fixture
def tuner(tmp_path):
    t = tune.Tuner("none", tmp_path / "original.param", tmp_path)
    t.link = Boat()
    t.link.state(LOITER)
    drain(t)
    t.upkeep()
    drain(t)
    assert t.known()
    return t


def drain(t):
    while t.link.waiting:
        t.read()


def send(t, **settings):
    t.take({"do": "send", "settings": settings})


def test_sends_only_what_differs_and_remembers_the_original(tuner):
    send(tuner, LOIT_RADIUS=0.3, ATC_STR_RAT_I=0.2)
    assert tuner.link.sent == [("LOIT_RADIUS", 0.3)]
    assert tune.load(tuner.original) == {"LOIT_RADIUS": 0.5}
    tuner.take({"do": "back"})
    assert tuner.link.has["LOIT_RADIUS"] == 0.5
    assert not tuner.original.exists() and not tuner.history


def test_refuses_unless_holding_or_disarmed(tuner):
    tuner.link.state(MANUAL)
    drain(tuner)
    send(tuner, LOIT_RADIUS=0.3)
    assert not tuner.link.sent and "Nothing was sent" in tuner.note
    tuner.link.state(MANUAL, armed=False)
    drain(tuner)
    send(tuner, LOIT_RADIUS=0.3)
    assert tuner.link.sent


def test_back_works_after_switching_to_manual(tuner):
    send(tuner, LOIT_RADIUS=0.3)
    tuner.link.state(MANUAL)
    drain(tuner)
    tuner.take({"do": "back"})
    assert tuner.link.has["LOIT_RADIUS"] == 0.5


def test_switching_to_manual_stops_the_rest(tuner):
    # the mode change arrives just before the first setting is confirmed
    tuner.link.after = lambda: (tuner.link.state(MANUAL), tuner.link.waiting.insert(0, tuner.link.waiting.pop()))
    send(tuner, LOIT_RADIUS=0.3, ATC_STR_RAT_I=0)
    assert [n for n, _ in tuner.link.sent] == ["LOIT_RADIUS"]
    assert tuner.note.startswith("STOPPED") and "Not sent: ATC_STR_RAT_I" in tuner.note


def test_unconfirmed_setting_is_reported_and_can_be_undone(tuner):
    tuner.link.deaf.add("ATC_STR_RAT_I")
    send(tuner, LOIT_RADIUS=0.3, ATC_STR_RAT_I=0, ATC_SPEED_P=0.5)
    assert "ATC_STR_RAT_I was not confirmed" in tuner.note and tuner.link.has["ATC_SPEED_P"] == 1
    assert tuner.settings["ATC_STR_RAT_I"] is None  # never shows a guess
    tuner.link.deaf.clear()
    tuner.link.state(LOITER)  # still in contact
    drain(tuner)
    tuner.take({"do": "back"})
    assert tuner.link.has == {**START, "SERVO1_REVERSED": 1.0, "SERVO3_REVERSED": 0.0}


@pytest.mark.parametrize("settings", [{"LOIT_RADIUS": 20}, {"LOIT_RADIUS": float("nan")}, {"MOT_SLEWRATE": 0},
                                      {"ARMING_CHECK": 0}, {"LOIT_RADIUS": 0.3, "ATC_STR_RAT_P": 9}])
def test_refuses_bad_settings(tuner, settings):
    send(tuner, **settings)
    assert not tuner.link.sent and tuner.note and not tuner.original.exists()


def test_tells_the_boat_we_are_here_even_while_sending(tuner):
    settings = load(ROOT / "config/markbot.param")
    assert settings["MAV_GCS_SYSID"] <= tune.STATION <= settings["MAV_GCS_SYSID_HI"]
    before = tuner.link.beats
    tuner.link.deaf.add("LOIT_RADIUS")
    send(tuner, LOIT_RADIUS=0.3)  # four tries of a second each
    assert tuner.link.beats - before >= 3


def test_refuses_without_contact(tuner):
    tuner.beat -= 10
    send(tuner, LOIT_RADIUS=0.3)
    assert not tuner.link.sent and "No contact" in tuner.note


def test_a_change_starts_a_new_result(tuner):
    def hold(start, seconds, east):
        for i in range(seconds * 5):
            tuner.link.message(m.MAVLink_position_target_global_int_message(0, 5, 0, 327790000, -1172400000, *[0] * 9))
            tuner.link.message(m.MAVLink_servo_output_raw_message(0, 0, 1300, 1500, 1700, *[1500] * 5))
            tuner.link.message(m.MAVLink_global_position_int_message(
                (start + i // 5) * 1000 + i % 5 * 200, 327790000, -1172400000 + east, 0, 0, 0, 0, 0, 0))
            drain(tuner)
    hold(100, 40, 43)  # 43e-7 degrees of longitude is 0.40 m here
    assert tuner.right == tuner.left == pytest.approx(0.5)  # output 1 is reversed on the boat
    send(tuner, LOIT_RADIUS=0.3)
    hold(140, 40, 64)
    tuner.end_hold()
    first, second = (h.row for h in tuner.holds)
    assert first["typical"] == pytest.approx(0.40, abs=0.01) and first["outside"] == 0
    assert second["typical"] == pytest.approx(0.60, abs=0.01) and second["outside"] == 100
    assert first["seconds"] == 30 and tuner.holds[1].settings["LOIT_RADIUS"] == 0.3
    assert len(tuner.file.with_suffix(".csv").read_text().splitlines()) == 3


def test_an_order_given_while_disconnected_is_dropped(tmp_path):
    t = tune.Tuner(str(tmp_path / "missing"), tmp_path / "o", tmp_path)
    t._open = lambda: (_ for _ in ()).throw(OSError("No radio found."))
    t.orders.put({"do": "send", "settings": {"LOIT_RADIUS": 0.3}})
    t.thread.start()
    time.sleep(0.5)
    t.stop.set()
    t.thread.join(3)
    assert t.orders.empty() and t.note == "Not connected. Nothing was sent." and t.problem == "No radio found."
