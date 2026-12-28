"""Run ArduPilot Rover against our boat physics and drive it like an operator."""
import math
import os
import shutil
import socket
import struct
import subprocess
import threading
import time
from pathlib import Path

from pymavlink import mavutil

from tools.boat import Boat, GpsWander, Push, Water, serve
from tools.setup import RELEASE, TOOLS, ROOT

BINARY = TOOLS / f"rover-{RELEASE}" / "SITL_x86_64_linux_gnu" / "ardurover"
HOME = (32.7790, -117.2400)  # arbitrary point in Mission Bay
MANUAL, HOLD, LOITER, AUTO, RTL, GUIDED = 0, 4, 5, 10, 11, 15
METERS_PER_DEGREE = math.radians(1) * 6378137.0
mav = mavutil.mavlink


def position(north: float, east: float) -> tuple[int, int]:
    """Latitude and longitude, in 1e-7 degrees, of meters from HOME."""
    lat = HOME[0] + north / METERS_PER_DEGREE
    lon = HOME[1] + east / (METERS_PER_DEGREE * math.cos(math.radians(HOME[0])))
    return round(lat * 1e7), round(lon * 1e7)


class Sim:
    """One simulated boat. Use as a context manager; each run starts clean."""

    def __init__(self, name: str, water: Water | None = None, speedup: int = 20,
                 wander: GpsWander | None = None, seed: int = 1,
                 push: Push | None = None, heading: float = 0.0):
        self.instance = int(os.environ.get("MARKBOT_INSTANCE", "0"))
        self.folder = ROOT / ".sim" / name
        self.boat = Boat(water=water, wander=wander, seed=seed, push=push,
                         heading=heading)
        self.speedup = speedup
        self.channels = [1500] * 16
        self.channels[4:7] = [1000, 1000, 1000]
        self.mode = None
        self.armed = False
        self.has_position = False
        self.messages: list[str] = []

    def __enter__(self):
        shutil.rmtree(self.folder, ignore_errors=True)
        self.folder.mkdir(parents=True)
        offset = 10 * self.instance
        self._stop = threading.Event()
        self._physics = threading.Thread(
            target=serve, args=(self.boat, 9002 + offset, self._stop), daemon=True)
        self._physics.start()
        # MARKBOT_EXTRA_PARAMS lets a trial file override our settings.
        extra = os.environ.get("MARKBOT_EXTRA_PARAMS")
        defaults = [str(BINARY.parent / "rover.parm"), str(ROOT / "config/sim.param"),
                    str(ROOT / "config/markbot.param"),
                    *([str(Path(extra).resolve())] if extra else [])]
        self._output = open(self.folder / "console.txt", "w")
        self._process = subprocess.Popen(
            [BINARY, "--model", "JSON:127.0.0.1", "--speedup", str(self.speedup),
             "--home", f"{HOME[0]},{HOME[1]},0,0", "-I", str(self.instance),
             "--defaults", ",".join(defaults)],
            cwd=self.folder, stdout=self._output, stderr=subprocess.STDOUT,
            start_new_session=True)  # Ctrl+C reaches us first, so we close it tidily
        try:
            self._rc = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self._rc_port = 5501 + offset
            self.link = mavutil.mavlink_connection(
                f"tcp:127.0.0.1:{5760 + offset}", source_system=255, retries=20)
            self.link.wait_heartbeat(timeout=30)
            self.link.mav.request_data_stream_send(1, 1, mav.MAV_DATA_STREAM_ALL, 10, 1)
            self.handset()
        except BaseException:
            self.__exit__()
            raise
        return self

    def __exit__(self, *_):
        self._process.terminate()
        try:
            self._process.wait(5)
        except subprocess.TimeoutExpired:
            self._process.kill()
            self._process.wait()
        self._stop.set()
        self._physics.join(2)
        self._rc.close() if hasattr(self, "_rc") else None
        self.link.close() if hasattr(self, "link") else None
        self._output.close()

    # Handset
    def handset(self, **channels: int) -> None:
        """Move handset controls, e.g. handset(ch7=2000)."""
        for name, pwm in channels.items():
            self.channels[int(name[2:]) - 1] = pwm
        self._rc.sendto(struct.pack("<16H", *self.channels), ("127.0.0.1", self._rc_port))

    # Time and state
    def _read(self) -> None:
        m = self.link.recv_match(blocking=True, timeout=0.2)
        if m is None:
            return
        if m.get_type() == "HEARTBEAT" and m.get_srcComponent() == 1:
            self.mode = m.custom_mode
            self.armed = bool(m.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED)
        elif m.get_type() == "EKF_STATUS_REPORT":
            self.has_position = bool(m.flags & mav.EKF_POS_HORIZ_ABS)
        elif m.get_type() == "STATUSTEXT":
            self.messages.append(m.text)

    def wait(self, condition, seconds: float, what: str) -> None:
        """Wait up to this many SIMULATED seconds for a condition."""
        end, wall = self.boat.time + seconds, time.monotonic() + seconds + 30
        while not condition():
            if self.boat.time > end or time.monotonic() > wall:
                raise AssertionError(
                    f"timed out waiting for {what}; mode={self.mode} armed={self.armed} "
                    f"at N{self.boat.n:.1f} E{self.boat.e:.1f}; said {self.messages[-8:]}")
            self._read()

    def watch(self, seconds: float, sample):
        """Collect sample() for this many simulated seconds."""
        end, wall = self.boat.time + seconds, time.monotonic() + seconds + 30
        values = []
        while self.boat.time < end:
            assert time.monotonic() < wall, "simulator stopped advancing"
            self._read()
            values.append(sample())
        return values

    def distance(self, north: float, east: float) -> float:
        """True distance from a point, from the physics rather than GPS."""
        return math.hypot(self.boat.n - north, self.boat.e - east)

    # Commands
    def set_param(self, name: str, value: float) -> None:
        for _ in range(4):  # it can ignore the first request while starting up
            self.link.mav.param_set_send(1, 1, name.encode(), value, mav.MAV_PARAM_TYPE_REAL32)
            reply = self.link.recv_match(
                type="PARAM_VALUE", condition=f"PARAM_VALUE.param_id=='{name}'",
                blocking=True, timeout=3)
            if reply is not None and abs(reply.param_value - value) < 1e-3:
                return
        raise AssertionError(f"{name} did not change to {value:g}")

    def get_params(self) -> dict[str, float]:
        self.link.mav.param_request_list_send(1, 1)
        found: dict[str, float] = {}
        while (m := self.link.recv_match(type="PARAM_VALUE", blocking=True, timeout=3)):
            found[m.param_id] = m.param_value
            if len(found) >= m.param_count:
                break
        return found

    def set_mode(self, mode: int) -> None:
        self.link.mav.set_mode_send(1, mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode)
        self.wait(lambda: self.mode == mode, 10, f"mode {mode}")

    def arm(self) -> None:
        """Arm with the handset switch, retrying until pre-arm checks pass.

        Waits for a position first: ArduPilot refuses Loiter and Auto without
        one, and does not retry until the mode switch moves again.
        """
        self.wait(lambda: self.has_position, 120, "position fix")
        for _ in range(30):
            self.handset(ch5=1000)
            self.watch(2, lambda: None)
            self.handset(ch5=2000)
            self.watch(2, lambda: None)
            if self.armed:
                return
        raise AssertionError(f"did not arm: {self.messages[-10:]}")

    def go_to(self, north: float, east: float) -> None:
        """Send a new position, as the shore laptop would."""
        lat, lon = position(north, east)
        self.link.mav.command_int_send(
            1, 1, mav.MAV_FRAME_GLOBAL_RELATIVE_ALT, mav.MAV_CMD_DO_REPOSITION, 0, 0,
            -1, mav.MAV_DO_REPOSITION_FLAGS_CHANGE_MODE, 0, 0, lat, lon, 0)
        self.wait(lambda: self.mode == GUIDED, 10, "guided mode")

    def _upload(self, items: list, kind: int) -> None:
        self.link.mav.mission_count_send(1, 1, len(items), kind)
        while True:
            m = self.link.recv_match(type=["MISSION_REQUEST", "MISSION_REQUEST_INT",
                                           "MISSION_ACK"], blocking=True, timeout=10)
            assert m is not None, "upload timed out"
            if m.get_type() == "MISSION_ACK":
                assert m.type == mav.MAV_MISSION_ACCEPTED, f"upload rejected: {m.type}"
                return
            command, param1, (lat, lon) = items[m.seq]
            self.link.mav.mission_item_int_send(
                1, 1, m.seq, mav.MAV_FRAME_GLOBAL_RELATIVE_ALT, command, 0, 1,
                param1, 0, 0, 0, lat, lon, 0, kind)

    def load_mission(self, *points) -> None:
        items = [(mav.MAV_CMD_NAV_WAYPOINT, 0, position(*p)) for p in ((0, 0), *points)]
        self._upload(items, mav.MAV_MISSION_TYPE_MISSION)

    def load_fence(self, *corners) -> None:
        items = [(mav.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION, len(corners), position(*c))
                 for c in corners]
        self._upload(items, mav.MAV_MISSION_TYPE_FENCE)

    def logs(self) -> list[Path]:
        return sorted((self.folder / "logs").glob("*.BIN"))
