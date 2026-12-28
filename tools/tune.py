"""Tune the real boat over the radio, from a page in the browser.

./mb tune               connect over USB if plugged in, else the ground radio
./mb tune --practice    the same page on a simulated boat

Close QGroundControl first: only one program can use the radio.
The boat drives home 20 s after this page closes, unless another ground station
takes over. Disarm first.
The page can change tuning settings, and nothing else. It cannot arm, drive,
change mode or move the mark: the handset does that.
"""
import argparse
import csv
import fcntl
import math
import os
import queue
import termios
import threading
import time
from collections import deque
from pathlib import Path

import numpy as np
from pymavlink import mavutil

from tools.board import RADIO, USB
from tools.boat import effort
from tools.experiment import FOLDER, ORIGINAL, score
from tools.live import MODES, TUNABLE, host
from tools.loiter import GOAL
from tools.params import ROOT, load, load_reference
from tools.sitl import AUTO, GUIDED, LOITER, METERS_PER_DEGREE

mav = mavutil.mavlink
PAGE = ROOT / "web" / "tune.html"
SETTINGS = (*TUNABLE, "WP_RADIUS")
WIRING = ("SERVO1_REVERSED", "SERVO3_REVERSED")
# Narrower than ArduPilot allows, where its range includes "no limit" (0) or
# values that would let the boat wander off
LIMITS = {"LOIT_RADIUS": (0.1, 5), "LOIT_SPEED_GAIN": (0.1, 5), "ATC_STR_RAT_MAX": (5, 120),
          "ATC_ACCEL_MAX": (0.1, 3), "MOT_SLEWRATE": (5, 1000), "MOT_THST_ASYM": (1, 3),
          "WP_RADIUS": (0.5, 5)}
# Messages the page needs, and how many a second
RATES = {mav.MAVLINK_MSG_ID_GLOBAL_POSITION_INT: 5, mav.MAVLINK_MSG_ID_ATTITUDE: 5,
         mav.MAVLINK_MSG_ID_SERVO_OUTPUT_RAW: 5, mav.MAVLINK_MSG_ID_POSITION_TARGET_GLOBAL_INT: 2}
STALE = 3.0  # s without data before sending is refused
SETTLE = 10.0  # s left out of each result after a switch or change
SHORTEST = 10.0  # s of data before a result is shown
STATION = 250  # our MAVLink system ID. Must be from MAV_GCS_SYSID to MAV_GCS_SYSID_HI


def limits() -> dict:
    reference = load_reference()
    return {n: LIMITS.get(n) or tuple(float(reference[n]["Range"][k]) for k in ("low", "high"))
            for n in SETTINGS}


def same(a: float | None, b: float | None) -> bool:
    return a is not None and b is not None and abs(a - b) <= 1e-4 * max(1, abs(b))


class Hold:
    """Results for one stretch of Loiter with one set of settings."""

    def __init__(self, number: int, settings: dict, label: str, start: float):
        self.number, self.settings, self.label = number, settings, label
        self.start, self.began = start, time.strftime("%H:%M:%S")
        self.samples: list = []  # (time, distance, left, right)
        self.turns: list = []
        self.row: dict | None = None

    def add(self, t: float, distance: float, left: float, right: float, turn: float) -> None:
        if t - self.start < SETTLE:
            return
        self.samples.append((t, distance, left, right))
        self.turns.append(turn)

    def result(self) -> dict | None:
        if not self.samples or self.samples[-1][0] - self.samples[0][0] < SHORTEST:
            return None
        s = score(self.samples)
        return {"number": self.number, "label": self.label, "began": self.began,
                "seconds": round(s["seconds"]), "typical": round(s["typical"], 3),
                "worst": round(s["worst"], 3),
                "outside": round(100 * float(np.mean([x[1] > GOAL for x in self.samples])), 1),
                "turn": round(float(np.std(self.turns)), 1), "jerk": round(s["jerk"], 1)}


class Tuner:
    """Owns the radio link. Everything touching it happens on one thread."""

    replay = None

    def __init__(self, address: str | None = None, original: Path = ORIGINAL,
                 folder: Path = ROOT / "logs", practice: bool = False):
        self.address, self.original, self.folder, self.practice = address, original, folder, practice
        self.orders: queue.Queue = queue.Queue()
        self.changed = threading.Condition()
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.limits = limits()
        self.file = folder / time.strftime("tune-%Y-%m-%d-%H%M%S")
        self.link = None
        self.said = -math.inf  # when we last told the boat we are here
        self.system: int | None = None
        self.history: list[dict] = []  # what each change replaced, for "Back to previous"
        self.holds: list[Hold] = []
        self.count = 0
        self.messages: deque = deque(maxlen=5)
        self.note, self.problem, self.sending, self.published = "", "", "", 0.0
        self.forget()
        self.state: dict = self.snapshot()

    def forget(self) -> None:
        """Nothing is known about the boat until it says so again."""
        self.settings: dict[str, float | None] = dict.fromkeys(SETTINGS)
        self.wiring: dict[str, float | None] = dict.fromkeys(WIRING)
        self.mode, self.armed, self.origin, self.mark, self.place = None, False, None, None, None
        self.yaw = self.turn = self.left = self.right = 0.0
        self.beat = self.fix = -math.inf  # when each was last heard
        self.signal: int | None = None
        self.hold: Hold | None = None
        self.asked = self.tuned = 0.0
        self.heard: dict[int, int] = dict.fromkeys(RATES, 0)

    # Link
    def _run(self) -> None:
        while not self.stop.is_set():
            try:
                self._open()
                while not self.stop.is_set():
                    self.read()
                    self.upkeep()
                    while not self.orders.empty():
                        self.take(self.orders.get())
                    if time.monotonic() - max(self.beat, self.opened) > 10:
                        raise OSError("Nothing heard from the boat for 10 s. Is it on, and is its radio connected?")
            except Exception as error:  # keep trying: the radio may be unplugged and return
                self.problem = str(error)[:300]
            finally:
                self._close()
            for _ in range(10):
                while not self.orders.empty():  # never keep one to send later
                    self.orders.get()
                    self.note = "Not connected. Nothing was sent."
                self.publish()
                if self.stop.wait(0.2):
                    break
        self.publish()

    def _open(self) -> None:
        address = self.address or (USB if os.path.exists(USB) else RADIO)
        serial = address.startswith("/dev/")
        if serial and not os.path.exists(address):
            raise OSError("No radio found. Plug the ground radio into this computer.")
        self.link = mavutil.mavlink_connection(address, baud=57600, source_system=STATION)
        if serial:  # stop another program from taking half of what arrives
            try:
                fcntl.ioctl(self.link.port.fileno(), termios.TIOCEXCL)
            except OSError:
                pass
        self.folder.mkdir(parents=True, exist_ok=True)
        self.link.setup_logfile(str(self.file.with_suffix(".tlog")), mode="ab")
        self.opened = time.monotonic()

    def _close(self) -> None:
        self.end_hold()
        link, self.link = self.link, None
        if link:
            if link.logfile:
                link.logfile.close()
            link.close()
        self.settings = dict.fromkeys(SETTINGS)
        self.wiring = dict.fromkeys(WIRING)
        self.mode = None

    def read(self) -> None:
        if time.monotonic() - self.said > 1:  # here because it also runs while sending settings
            self.said = time.monotonic()
            self.link.mav.heartbeat_send(mav.MAV_TYPE_GCS, mav.MAV_AUTOPILOT_INVALID, 0, 0, 0)
        m = self.link.recv_match(blocking=True, timeout=0.05)
        if m is not None and m.get_type() != "BAD_DATA":
            self.hear(m)
        if time.monotonic() - self.published > 0.1:
            self.publish()

    def hear(self, m) -> None:
        kind, now = m.get_type(), time.monotonic()
        if kind == "RADIO_STATUS":  # comes from the radio, not the boat
            self.signal = min(m.rssi, m.remrssi)
            return
        if kind == "HEARTBEAT":
            if m.autopilot != mav.MAV_AUTOPILOT_ARDUPILOTMEGA or m.get_srcComponent() != 1:
                return
            if self.system is None:
                self.system = m.get_srcSystem()
        if m.get_srcSystem() != self.system:
            return
        if kind == "HEARTBEAT":
            self.beat, self.problem = now, ""
            if m.custom_mode != self.mode:
                self.mode, self.mark = m.custom_mode, None  # each mode has its own target
                self.end_hold()
            self.armed = bool(m.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED)
            if not self.armed:
                self.end_hold()
        elif kind == "PARAM_VALUE":
            if m.param_id in self.wiring:
                self.wiring[m.param_id] = m.param_value
            elif m.param_id in self.settings:
                if not same(self.settings[m.param_id], m.param_value):
                    self.end_hold()
                self.settings[m.param_id] = round(m.param_value, 6)
        elif kind == "ATTITUDE":
            self.yaw, self.turn = m.yaw, math.degrees(m.yawspeed)
        elif kind == "SERVO_OUTPUT_RAW" and m.port == 0:
            self.left = effort(m.servo1_raw) * (-1 if self.wiring["SERVO1_REVERSED"] else 1)
            self.right = effort(m.servo3_raw) * (-1 if self.wiring["SERVO3_REVERSED"] else 1)
        elif kind == "POSITION_TARGET_GLOBAL_INT" and self.mode in (LOITER, GUIDED, AUTO):
            if self.origin and (m.lat_int or m.lon_int):
                self.mark = self.meters(m.lat_int, m.lon_int)
        elif kind == "GLOBAL_POSITION_INT" and (m.lat or m.lon):
            self.origin = self.origin or (m.lat, m.lon)
            self.place, self.fix = self.meters(m.lat, m.lon), now
            self.measure(m.time_boot_ms / 1000)
        elif kind == "STATUSTEXT":
            self.messages.append(m.text)
        if m.get_msgId() in self.heard:
            self.heard[m.get_msgId()] += 1

    def meters(self, lat: int, lon: int) -> tuple[float, float]:
        """North and east of the first position heard."""
        return ((lat - self.origin[0]) / 1e7 * METERS_PER_DEGREE,
                (lon - self.origin[1]) / 1e7 * METERS_PER_DEGREE * math.cos(math.radians(self.origin[0] / 1e7)))

    def upkeep(self) -> None:
        """Ask for whatever has not arrived. The radio drops messages."""
        now = time.monotonic()
        if self.system is None or now - self.beat > STALE:
            return
        if now - self.asked > 1:
            self.asked = now
            if self.link.logfile:
                self.link.logfile.flush()  # so a crash loses a second, not a minute
            for name, value in {**self.settings, **self.wiring}.items():
                if value is None:
                    self.link.mav.param_request_read_send(self.system, 1, name.encode(), -1)
        if now - self.tuned > 5:
            passed, self.tuned = min(5.5, now - self.tuned), now
            for message, rate in RATES.items():
                if self.heard[message] < 0.6 * rate * passed:
                    self.link.mav.command_long_send(self.system, 1, mav.MAV_CMD_SET_MESSAGE_INTERVAL,
                                                    0, message, 1e6 / rate, 0, 0, 0, 0, 0)
                self.heard[message] = 0

    # Results
    def distance(self) -> float | None:
        return math.dist(self.place, self.mark) if self.place and self.mark else None

    def measure(self, t: float) -> None:
        if not (self.armed and self.mode == LOITER and self.mark) or self.sending or not self.known():
            return
        if self.hold is None:
            self.count += 1
            self.hold = Hold(self.count, dict(self.settings), self.name(), t)
        self.hold.add(t, self.distance(), self.left, self.right, self.turn)

    def end_hold(self) -> None:
        hold, self.hold = self.hold, None
        if hold and (row := hold.result()):
            hold.row = row
            self.holds.append(hold)
            self.write_results()

    def write_results(self) -> None:
        with open(self.file.with_suffix(".csv"), "w", newline="") as f:
            out = csv.DictWriter(f, [*self.holds[0].row, *SETTINGS])
            out.writeheader()
            out.writerows({**h.row, **h.settings} for h in self.holds)

    def known(self) -> bool:
        return None not in self.settings.values() and None not in self.wiring.values()

    # Settings
    def before(self) -> dict:
        """How the boat was before any idea. Shared with ./mb experiment try."""
        return load(self.original) if self.original.exists() else {}

    def ideas(self) -> dict[str, dict]:
        """Each saved idea as the full change it means, undoing the previous idea too."""
        before, found = self.before(), {}
        for path in sorted(FOLDER.glob("[!.]*.param")):
            try:
                idea = load(path)
            except (ValueError, OSError):
                continue
            if set(idea) <= set(SETTINGS):
                found[path.stem] = {n: v for n, v in {**before, **idea}.items() if n in SETTINGS}
        return found

    def name(self) -> str:
        """The saved idea the boat has now, or what makes it different."""
        matches = [(len(load(FOLDER / f"{n}.param")), n) for n, idea in self.ideas().items()
                   if all(same(self.settings[s], v) for s, v in idea.items())]
        if matches and (max(matches)[0] or not self.before()):
            return max(matches)[1]
        changed = {n: v for n, v in self.before().items() if n in SETTINGS and not same(self.settings[n], v)}
        return ", ".join(f"{n} {self.settings[n]:g}" for n in changed) or "baseline"

    def may_send(self) -> str:
        """Why settings cannot be sent now, or nothing."""
        if time.monotonic() - self.beat > STALE:
            return "No contact with the boat."
        if self.armed and self.mode != LOITER:
            return "Switch the handset to Loiter first, or disarm."
        return ""

    def take(self, order: dict) -> None:
        try:
            self.note = ""
            if order.get("do") == "send":
                self.change({str(n): float(v) for n, v in dict(order["settings"]).items()})
            elif order.get("do") == "back":
                self.back()
            else:
                raise ValueError(f"unknown order {order.get('do')}")
        except (KeyError, TypeError, ValueError) as error:
            self.note = str(error)[:300]
        finally:
            self.sending = ""

    def change(self, wanted: dict) -> None:
        for name, value in wanted.items():
            if name not in SETTINGS:
                raise ValueError(f"Cannot change {name} from here.")
            low, high = self.limits[name]
            if not low <= value <= high:  # also refuses nan
                raise ValueError(f"{name} must be from {low:g} to {high:g}. Nothing was sent.")
        if reason := self.may_send():
            raise ValueError(f"{reason} Nothing was sent.")
        if not self.known():
            raise ValueError("Still reading the boat's settings. Try again in a moment.")
        wanted = {n: v for n, v in wanted.items() if not same(self.settings[n], v)}
        if not wanted:
            raise ValueError("The boat already has those settings.")
        before = self.before()
        for name in wanted:
            before.setdefault(name, self.settings[name])
        self.original.write_text("".join(f"{n},{v:.9g}\n" for n, v in before.items()))
        self.history.append({n: self.settings[n] for n in wanted})
        self.write(wanted, careful=True)
        if all(same(self.settings.get(n), v) for n, v in before.items()):
            self.original.unlink(missing_ok=True)

    def back(self) -> None:
        """Undo the last change. Allowed in any mode, because it may be urgent."""
        if not self.history:
            raise ValueError("Nothing to go back to.")
        if time.monotonic() - self.beat > STALE:
            raise ValueError("No contact with the boat. Nothing was sent.")
        if self.write(self.history[-1], careful=False):
            self.history.pop()
        before = self.before()
        if before and all(same(self.settings.get(n), v) for n, v in before.items()):
            self.original.unlink(missing_ok=True)

    def write(self, wanted: dict, careful: bool) -> bool:
        """Send each setting until the boat repeats it back. Says exactly what took."""
        self.end_hold()
        took, missed = [], []
        for i, (name, value) in enumerate(wanted.items(), 1):
            if careful:  # stop at the first sign of trouble
                reason = (f"{missed[0]} was not confirmed." if missed else self.may_send()
                          or ("another order came in." if not self.orders.empty() else ""))
                if reason:
                    self.note = (f"STOPPED: {reason} Took: {', '.join(took) or 'nothing'}. "
                                 f"Not sent: {', '.join(list(wanted)[i - 1:])}.")
                    return False
            self.sending = f"Sending {name}, {i} of {len(wanted)}"
            (took if self.put(name, value) else missed).append(name)
        if missed:
            self.note = f"NOT confirmed: {', '.join(missed)}. Check the values below" + (
                f". Took: {', '.join(took)}." if took else ".")
            return False
        self.note = f"The boat has all {len(took)} changes." if len(took) > 1 else f"The boat has the new {took[0]}."
        return True

    def put(self, name: str, value: float) -> bool:
        for _ in range(4):
            self.settings[name] = None  # unknown until the boat answers
            self.link.mav.param_set_send(self.system, 1, name.encode(), value, mav.MAV_PARAM_TYPE_REAL32)
            end = time.monotonic() + 1
            while time.monotonic() < end and not self.stop.is_set():
                self.read()
                if same(self.settings[name], value):
                    return True
        return False

    # Page
    def publish(self) -> None:
        self.published = time.monotonic()
        with self.changed:
            self.state = self.snapshot()
            self.changed.notify_all()

    def snapshot(self) -> dict:
        now, r = time.monotonic(), lambda x: x and [round(v, 3) for v in x]
        age = lambda t: None if t == -math.inf else round(now - t, 1)
        live = self.hold.result() if self.hold else None
        return {"problem": self.problem, "practice": self.practice,
                "age": age(self.beat), "fixAge": age(self.fix),
                "mode": MODES.get(self.mode, "Other" if self.mode is not None else None), "armed": self.armed,
                "place": r(self.place), "mark": r(self.mark), "distance": self.distance(),
                "yaw": round(self.yaw, 4), "turn": round(self.turn, 1),
                "left": round(self.left, 3), "right": round(self.right, 3), "signal": self.signal,
                "settings": self.settings, "limits": self.limits, "refuse": self.may_send(),
                "ideas": self.ideas(), "canGoBack": self.history[-1] if self.history else None,
                "sending": self.sending, "note": self.note, "messages": list(self.messages),
                "file": str(self.file), "goal": GOAL, "settling": bool(self.hold) and live is None,
                "results": [h.row for h in self.holds] + ([{**live, "now": True}] if live else [])}


def practice(ready: queue.Queue, stop: threading.Event) -> None:
    """A simulated boat already holding in Loiter, with the pool's pushes."""
    from tools.boat import PUSH_FILE, Push
    from tools.sitl import Sim
    os.environ.setdefault("MARKBOT_INSTANCE", "40")  # clear of ./mb sim and simtest
    try:
        with Sim("practice", push=Push.load(3) if PUSH_FILE.exists() else None) as sim:
            sim.load_fence((-60, -60), (-60, 60), (60, 60), (60, -60))
            sim.arm()
            sim.handset(ch6=1500)
            sim.wait(lambda: sim.mode == LOITER, 10, "loiter")
            sim.set_param("SIM_SPEEDUP", 1)
            ready.put(f"tcp:127.0.0.1:{5762 + 10 * sim.instance}")
            while not stop.is_set():
                sim._read()
    except Exception as error:
        ready.put(error)


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--practice", action="store_true", help="use a simulated boat")
    p.add_argument("--port", help=f"default: {USB} if present, else {RADIO} (radio)")
    p.add_argument("--web-port", type=int, default=8770)
    p.add_argument("--no-open", action="store_true", help="do not open a browser")
    a = p.parse_args(argv)
    if not a.practice:
        host(Tuner(a.port), a.web_port, PAGE, "Tuning page", not a.no_open)
        return 0
    ready, stop = queue.Queue(), threading.Event()
    boat = threading.Thread(target=practice, args=(ready, stop), daemon=True)
    boat.start()
    print("Starting the simulated boat, about 15 seconds...", flush=True)
    try:
        address = ready.get()
        if isinstance(address, Exception):
            raise SystemExit(f"The simulated boat did not start: {address}")
        folder = ROOT / ".sim" / "practice"  # never touches the real boat's records
        host(Tuner(address, folder / "original.param", folder, practice=True),
             a.web_port, PAGE, "Practice page", not a.no_open)
    finally:
        stop.set()
        boat.join(15)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
