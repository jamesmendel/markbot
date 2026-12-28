"""Live simulator in the browser: the real firmware on the fitted boat.

./mb sim                          drive, hold, change wind and settings
./mb sim --replay LOG [--hold 4]  repeat a real hold beside the recording
"""
import argparse
import json
import math
import queue
import re
import signal
import threading
import time
import webbrowser
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np

from pymavlink import mavutil

from tools.boat import PUSH_FILE, Push, Water
from tools.params import ROOT, load
from tools.sitl import AUTO, GUIDED, HOLD, HOME, LOITER, MANUAL, METERS_PER_DEGREE, Sim

PAGE = ROOT / "web" / "sim.html"
MODES = {MANUAL: "Manual", HOLD: "Hold", LOITER: "Loiter", AUTO: "Auto", GUIDED: "Go to mark"}
TUNABLE = ("LOIT_RADIUS", "LOIT_SPEED_GAIN", "ATC_STR_ANG_P", "ATC_STR_RAT_MAX",
           "ATC_STR_RAT_FF", "ATC_STR_RAT_P", "ATC_STR_RAT_I", "ATC_STR_RAT_D",
           "ATC_SPEED_P", "ATC_SPEED_I", "ATC_ACCEL_MAX", "MOT_SLEWRATE", "MOT_THR_MIN", "MOT_THST_ASYM")
FENCE = [(-150, -150), (-150, 150), (150, 150), (150, -150)]


def recording(path: Path, number: int) -> dict:
    """One real hold, placed around its mark, for the page to draw."""
    from tools.identify import STEP, read_run
    run = read_run(path)
    if not 1 <= number <= len(run.holds):
        raise SystemExit(f"This log has holds 1 to {len(run.holds)}.")
    hold = run.holds[number - 1]
    i = np.flatnonzero((run.t >= hold.start) & (run.t < hold.end) & run.valid & run.armed)[::round(0.1 / STEP)]
    mark_n = np.median(run.n[i] + run.distance[i] * np.cos(run.bearing[i]))
    mark_e = np.median(run.e[i] + run.distance[i] * np.sin(run.bearing[i]))
    return {"hold": number, "settings": hold.settings, "heading": float(run.yaw[i[0]]),
            "track": {"step": 0.1, "n": np.round(run.n[i] - mark_n, 3).tolist(),
                      "e": np.round(run.e[i] - mark_e, 3).tolist(),
                      "yaw": np.round(run.yaw[i], 3).tolist(),
                      "distance": np.round(run.distance[i], 3).tolist(),
                      "turn": np.round(np.degrees(run.turn[i]), 1).tolist(),
                      "left": np.round(run.left[i], 3).tolist(),
                      "right": np.round(run.right[i], 3).tolist()}}


class Live:
    """Owns the simulator. Everything touching it happens on one thread."""

    def __init__(self, replay: dict | None = None):
        self.replay = replay
        self.orders: queue.Queue = queue.Queue()
        self.changed = threading.Condition()
        self.state: dict = {"status": "starting"}
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)

    def publish(self, state: dict) -> None:
        with self.changed:
            self.state = state
            self.changed.notify_all()

    def _run(self) -> None:
        while not self.stop.is_set():
            self.publish({"status": "starting"})
            try:
                self._session()
            except Exception as error:
                if self.stop.is_set():
                    return
                self.publish({"status": "failed", "error": str(error)[:300]})
                while not self.stop.is_set():  # wait for Restart
                    try:
                        if self.orders.get(timeout=0.3).get("do") == "restart":
                            break
                    except queue.Empty:
                        pass

    def _session(self) -> None:
        heading = self.replay["heading"] if self.replay else 0.0
        with Sim("live", speedup=20, heading=heading) as sim:
            self.sim = sim
            self.air, self.flow, self.push_kind = (0.0, 0.0), (0.0, 0.0), "off"
            self.push_hold = self.replay["hold"] if self.replay else 3
            self.estop, self.note, self.speed, self.mark = False, "", 1, None
            if self.replay:
                from tools.loiter import shaping
                for name, value in shaping(self.replay["settings"]).items():
                    if name in TUNABLE:
                        sim.set_param(name, value)
            # Ask for the target position, so the page shows the true mark
            sim.link.mav.command_long_send(1, 1, mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                                           0, 87, 200000, 0, 0, 0, 0, 0)
            sim.load_fence(*FENCE)
            sim.arm()
            actual = sim.get_params()
            self.settings = {n: round(actual[n], 5) for n in TUNABLE if n in actual}
            self.original = dict(self.settings)
            sim.set_mode(LOITER)
            self.set_speed(1)
            self.start = sim.boat.time
            if self.replay or PUSH_FILE.exists():
                self.order({"do": "push", "kind": "gusts" if self.replay else "calm"})
            seen, last, recent = 0, 0.0, deque()
            while not self.stop.is_set():
                sim._read()
                target = sim.link.messages.get("POSITION_TARGET_GLOBAL_INT")
                if target and sim.mode in (LOITER, AUTO, GUIDED):
                    self.mark = ((target.lat_int / 1e7 - HOME[0]) * METERS_PER_DEGREE,
                                 (target.lon_int / 1e7 - HOME[1]) * METERS_PER_DEGREE
                                 * math.cos(math.radians(HOME[0])))
                while not self.orders.empty():
                    order = self.orders.get()
                    if order.get("do") == "restart":
                        return
                    try:
                        self.note = ""
                        self.order(order)
                    except (AssertionError, KeyError, ValueError, TypeError) as error:
                        self.note = str(error)[:200]
                now = time.monotonic()
                if now - last >= 0.05:
                    last = now
                    self.publish(self.snapshot(sim.messages[seen:][-4:]))
                    seen = len(sim.messages)
                if sim._process.poll() is not None:
                    raise RuntimeError("ArduPilot stopped. See .sim/live/console.txt")

    def set_speed(self, speed: int) -> None:
        self.sim.set_param("SIM_SPEEDUP", speed)
        self.speed = speed

    def order(self, o: dict) -> None:
        sim, do = self.sim, o["do"]
        if do == "drive":
            turn, go = (max(-1.0, min(1.0, float(o[k]))) for k in ("turn", "go"))
            sim.handset(ch1=round(1500 + 500 * turn), ch3=round(1500 + 500 * go))
        elif do == "mode":
            sim.handset(ch1=1500, ch3=1500)
            mode = {"manual": MANUAL, "loiter": LOITER, "auto": AUTO}[o["mode"]]
            if mode == AUTO:
                sim.load_mission(self.mark or (0, 0))
            sim.set_mode(mode)
        elif do == "mark":
            n, e = float(o["n"]), float(o["e"])
            if max(abs(n), abs(e)) > 130:
                raise ValueError("That mark is outside the fence.")
            sim.go_to(n, e)
        elif do == "estop":
            self.estop = bool(o["on"])
            sim.handset(ch7=2000 if self.estop else 1000)
        elif do == "water":  # wind blows FROM, current flows TOWARD, degrees
            wind, side = min(20.0, max(0.0, float(o["wind"]))), math.radians(float(o["wind_from"]) + 180)
            flow, way = min(2.0, max(0.0, float(o["current"]))), math.radians(float(o["current_to"]))
            sim.boat.water = Water(flow * math.cos(way), flow * math.sin(way),
                                   wind * math.cos(side), wind * math.sin(side))
        elif do == "push":
            kind = o["kind"]
            if kind not in ("off", "calm", "gusts"):
                raise ValueError(kind)
            push = None if kind == "off" else Push.load(self.push_hold, gusts=kind == "gusts")
            if push:
                push.start = sim.boat.time
            sim.boat.push, self.push_kind = push, kind
        elif do == "set":
            name, value = o["name"], float(o["value"])
            if name not in TUNABLE or not math.isfinite(value):
                raise ValueError(f"cannot set {name}")
            sim.set_param(name, value)
            self.settings[name] = value
        elif do == "speed":
            self.set_speed({1: 1, 2: 2, 5: 5}[int(o["speed"])])
        elif do == "save":
            self.note = self.save(str(o["name"]))
        else:
            raise ValueError(f"unknown order {do}")

    def save(self, name: str) -> str:
        """Write the settings that differ from the boat's to experiments/NAME.param."""
        name = re.sub(r"[^a-z0-9]+", "-", name.lower()).strip("-")
        baseline = {**self.original, **{n: v for p in ("sim", "markbot")
                    for n, v in load(ROOT / f"config/{p}.param").items() if n in TUNABLE}}
        changed = {n: v for n, v in self.settings.items() if abs(v - baseline[n]) > 1e-6}
        path = ROOT / "experiments" / f"{name}.param"
        if not name or not changed:
            raise ValueError("Give it a name." if changed else "Nothing differs from the boat's settings.")
        if path.exists():
            raise ValueError(f"experiments/{name}.param already exists. Pick another name.")
        path.write_text("# Saved from the live simulator\n" + "".join(f"{n},{v:g}\n" for n, v in changed.items()))
        return f"Saved. Compare it with: ./mb experiment sim {name}"

    def snapshot(self, messages: list) -> dict:
        b, w = self.sim.boat, self.sim.boat.water
        push = b.push.at(b.time)[:2] if b.push else (0, 0)
        most = b.hull.thrust
        return {"status": "running", "t": round(b.time - self.start, 2),
                "n": round(b.n, 3), "e": round(b.e, 3), "yaw": round(b.yaw, 4),
                "turn": round(math.degrees(b.yaw_rate), 1),
                "speed": round(math.hypot(b.vn, b.ve), 3),
                "left": round(b.command[0], 3), "right": round(b.command[1], 3),
                "thrust": [round(x / most, 3) for x in b.thrust],
                "amps": round(b.amps, 2), "push": [round(x, 2) for x in push],
                "wind": [w.wind_n, w.wind_e], "current": [w.current_n, w.current_e],
                "mode": MODES.get(self.sim.mode, str(self.sim.mode)), "armed": self.sim.armed,
                "estop": self.estop, "pushKind": self.push_kind, "rate": self.speed,
                "mark": self.mark and [round(x, 3) for x in self.mark],
                "settings": self.settings, "original": self.original,
                "note": self.note, "messages": messages}


def handler(live, port: int, page: Path = PAGE):
    hosts = {f"localhost:{port}", f"127.0.0.1:{port}"}

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_):
            pass

        def allowed(self) -> bool:
            """Only this computer's own page may read or steer the boat."""
            origin = self.headers.get("Origin")
            if self.headers.get("Host") in hosts and (
                    origin is None or origin.removeprefix("http://") in hosts):
                return True
            self.send_error(403)
            return False

        def reply(self, body: bytes, kind: str) -> None:
            self.send_response(200)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if not self.allowed():
                return
            if self.path == "/":
                self.reply(page.read_bytes(), "text/html; charset=utf-8")
            elif self.path == "/replay":
                track = live.replay and {"hold": live.replay["hold"], **live.replay["track"]}
                self.reply(json.dumps(track).encode(), "application/json")
            elif self.path == "/state":
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                try:
                    while not live.stop.is_set():
                        self.wfile.write(f"data: {json.dumps(live.state)}\n\n".encode())
                        self.wfile.flush()
                        with live.changed:
                            live.changed.wait(1)
                except (BrokenPipeError, ConnectionResetError):
                    pass
            else:
                self.send_error(404)

        def do_POST(self):
            if not self.allowed():
                return
            try:
                order = json.loads(self.rfile.read(min(int(self.headers["Content-Length"]), 4096)))
                assert self.path == "/order" and isinstance(order, dict)
            except (ValueError, TypeError, AssertionError):
                return self.send_error(400)
            live.orders.put(order)
            self.reply(b"{}", "application/json")

    return Handler


def host(live, port: int, page: Path, what: str, show: bool) -> None:
    """Serve the page to this computer until Ctrl+C, running live's thread beside it."""
    server = ThreadingHTTPServer(("127.0.0.1", port), handler(live, port, page))
    server.daemon_threads = True
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    live.thread.start()
    url = f"http://localhost:{port}"
    print(f"{what} at {url}  (Ctrl+C to stop)", flush=True)
    if show:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        live.stop.set()
        live.thread.join(15)  # lets it shut down cleanly


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--replay", type=Path, metavar="LOG")
    p.add_argument("--hold", type=int, default=4, help="which real hold to repeat (default 4)")
    p.add_argument("--port", type=int, default=8765)
    p.add_argument("--no-open", action="store_true", help="do not open a browser")
    a = p.parse_args(argv)
    live = Live(recording(a.replay, a.hold) if a.replay else None)
    host(live, a.port, PAGE, "Simulator", not a.no_open)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
