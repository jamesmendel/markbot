"""Mark Bot physics for ArduPilot's JSON simulator interface.

ArduPilot's own boat model never drifts, so it cannot test station-keeping.
This one adds current, wind, drag and motor lag. The numbers in
config/hull.json are fitted to a real log by tools/identify.py. Wind and
current response is still an ESTIMATE: the log is from a sheltered pool.
"""
import argparse
import json
import math
import os
import random
import socket
import struct
import threading
from dataclasses import asdict, dataclass, fields
from pathlib import Path

G = 9.80665
PACKET = struct.Struct("<HHI16H")
MAGIC = 18458
HULL_FILE = Path(__file__).resolve().parent.parent / "config" / "hull.json"
PUSH_FILE = HULL_FILE.with_name("pool_push.json")


@dataclass
class Hull:
    """Defaults are the guesses used before the first log; load() gets the fit.

    A log fixes only force divided by mass, so mass is assumed and the forces
    are "effective" values that go with it.
    """
    mass: float = 28.0             # kg, loaded, moving forward
    mass_side: float = 28.0        # kg, moving sideways (more water comes along)
    yaw_inertia: float = 5.0       # kg m^2
    thruster_spacing: float = 0.6  # m between thrusters
    thrust: float = 34.0           # N per thruster, full forward
    reverse: float = 1.0           # reverse thrust as a fraction of forward
    left: float = 1.0              # left thruster strength relative to right
    off_center: float = 0.0        # m, balance point to the right of the middle
    exponent: float = 2.0          # thrust ~ command ** exponent
    deadband: float = 0.0625       # command below which nothing happens
    lag: float = 0.0               # s, time constant of thrust build-up
    drag_u: float = 4.0            # forward drag, N per m/s
    drag_uu: float = 14.0          # N per (m/s)^2
    drag_v: float = 10.0           # sideways
    drag_vv: float = 60.0
    drag_r: float = 4.0            # turning, N m per rad/s
    drag_rr: float = 5.0
    side_center: float = 0.0       # m forward of center where side drag acts
    antenna: float = 0.0           # m forward of center to the GPS and Pixhawk
    windage: float = 0.25          # N per (m/s)^2 of apparent wind (GUESS)
    hotel_amps: float = 0.5
    max_amps: float = 17.0         # per thruster at full throttle
    amps_exponent: float = 3.0

    @classmethod
    def load(cls, path: Path | None = None) -> "Hull":
        """The fitted boat, or the original guesses if there is no fit yet.

        MARKBOT_HULL names another file, to check a result on a different boat.
        """
        path = path or os.environ.get("MARKBOT_HULL") or HULL_FILE
        if not Path(path).exists():
            return cls()
        known = {f.name for f in fields(cls)}
        data = json.loads(Path(path).read_text())["hull"]
        if unknown := set(data) - known:
            raise ValueError(f"{path}: unknown hull numbers {sorted(unknown)}")
        return cls(**data)

    def as_dict(self) -> dict:
        return asdict(self)


# The next three work on single numbers (simulating) and numpy arrays (fitting).
def _active(h: Hull, x):
    """Command size past the dead band, 0 to 1."""
    size = (abs(x) - h.deadband) / (1 - h.deadband)
    return size * (size > 0)


def steady_thrust(h: Hull, x):
    """Settled thrust in N for a command from -1 to 1."""
    return h.thrust * _active(h, x) ** h.exponent * ((x > 0) * 1.0 - (x < 0) * h.reverse)


def left_thrust(h: Hull, x):
    """Settled thrust of the left motor, which need not match the right one."""
    return steady_thrust(h, x) * h.left


def accelerations(h: Hull, u, v, r, left, right, push_u=0.0, push_v=0.0):
    """Forward, sideways and turning acceleration of the hull in the water.

    u, v: speed through the water; left, right: thrust now; push: wind force.
    """
    side = -(h.drag_v + h.drag_vv * abs(v)) * v
    du = (left + right + push_u - (h.drag_u + h.drag_uu * abs(u)) * u
          + h.mass_side * v * r) / h.mass
    dv = (side + push_v - h.mass * u * r) / h.mass_side
    # Last term: a hull slipping sideways tends to swing broadside
    dr = ((left - right) * h.thruster_spacing / 2 + (left + right) * h.off_center + side * h.side_center
          + (h.mass - h.mass_side) * u * v
          - (h.drag_r + h.drag_rr * abs(r)) * r) / h.yaw_inertia
    return du, dv, dr


@dataclass
class Water:
    current_n: float = 0.0  # m/s, direction the water moves toward
    current_e: float = 0.0
    wind_n: float = 0.0     # m/s, direction the air moves toward
    wind_e: float = 0.0


def effort(pwm: int) -> float:
    """Thruster command from -1 to 1; no pulse, or near 1500, is stop."""
    if pwm == 0 or abs(pwm - 1500) <= 25:
        return 0.0
    return max(-1.0, min(1.0, (pwm - 1500) / 400))


def command(pwm: int) -> float:
    """Raw command from -1 to 1. The hull's own dead band applies later."""
    return 0.0 if pwm == 0 else max(-1.0, min(1.0, (pwm - 1500) / 400))


class Push:
    """Push on the boat over time, recovered from one hold of a real log by
    tools/identify.py: leaf blower, slosh and wake. It is whatever the motors do
    not explain, so it also holds some model error. Repeats when it runs out."""
    STEP = 0.1  # s

    def __init__(self, rows, start: float = 0.0):
        self.rows = [tuple(map(float, r)) for r in rows]  # N north, N east, N m
        self.start = start

    @classmethod
    def load(cls, hold: int, path: Path = PUSH_FILE, gusts: bool = True) -> "Push":
        """The push during a hold, counted from 1, with or without its gusts."""
        return cls(json.loads(Path(path).read_text())["holds" if gusts else "calm"][hold - 1])

    def at(self, time: float) -> tuple:
        x = max(0.0, time - self.start) / self.STEP
        i, part = int(x), x % 1
        a, b = self.rows[i % len(self.rows)], self.rows[(i + 1) % len(self.rows)]
        return tuple(p + (q - p) * part for p, q in zip(a, b))


@dataclass
class GpsWander:
    """Slow GPS position error. The size is an ESTIMATE: the log has no truth."""
    size: float = 0.0      # m, typical error on each axis
    seconds: float = 60.0  # how long an error lasts


class Boat:
    """n, e, vn and ve are at the GPS antenna, which is what ArduPilot holds."""

    def __init__(self, hull: Hull | None = None, water: Water | None = None,
                 wander: GpsWander | None = None, seed: int = 1,
                 push: Push | None = None, heading: float = 0.0):
        self.push = push
        self.heading = heading  # rad, where the bow points at the start
        self.hull = hull or Hull.load()
        self.water = water or Water()
        self.wander = wander or GpsWander()
        self.seed = seed
        self.volts = 13.2
        self.reset()

    def reset(self) -> None:
        self.time = 0.0
        self.n = self.e = 0.0
        self.yaw = self.heading
        self.vn = self.ve = self.yaw_rate = 0.0
        self.u = self.v = 0.0          # through the water, at the hull center
        self.thrust = [0.0, 0.0]       # N now, left and right
        self.command = (0.0, 0.0)
        self.gps_error = [0.0, 0.0]
        self.accel = (0.0, 0.0)
        self.amps = self.hull.hotel_amps
        self._random = random.Random(self.seed)
        self._center = [-self.hull.antenna * math.cos(self.yaw),
                        -self.hull.antenna * math.sin(self.yaw)]
        w = self.water
        self._flow = (w.current_n, w.current_e)

    def _wander(self, value: float, size: float, seconds: float, dt: float) -> float:
        """Next value of a random signal with this typical size and duration."""
        if not size:
            return 0.0
        fade = min(1.0, dt / seconds)
        return value * (1 - fade) + self._random.gauss(0, size * math.sqrt(2 * fade))

    def step(self, left_pwm: int, right_pwm: int, dt: float) -> None:
        h, w = self.hull, self.water
        self.command = command(left_pwm), command(right_pwm)
        follow = dt / (h.lag + dt)
        wanted = left_thrust(h, self.command[0]), steady_thrust(h, self.command[1])
        for i in (0, 1):
            self.thrust[i] += (wanted[i] - self.thrust[i]) * follow
        c, s = math.cos(self.yaw), math.sin(self.yaw)

        if (w.current_n, w.current_e) != self._flow:  # keep speed over ground
            dn, de = self._flow[0] - w.current_n, self._flow[1] - w.current_e
            self.u += dn * c + de * s
            self.v += -dn * s + de * c
            self._flow = (w.current_n, w.current_e)

        ground_n = self.u * c - self.v * s + w.current_n
        ground_e = self.u * s + self.v * c + w.current_e
        air_n, air_e = w.wind_n - ground_n, w.wind_e - ground_e
        extra_n, extra_e, twist = self.push.at(self.time) if self.push else (0, 0, 0)
        wind = h.windage * math.hypot(air_n, air_e)
        fn = wind * air_n + extra_n
        fe = wind * air_e + extra_e
        du, dv, dr = accelerations(h, self.u, self.v, self.yaw_rate, *self.thrust,
                                   fn * c + fe * s, -fn * s + fe * c)
        dr += twist / h.yaw_inertia
        # Felt at the antenna, in body axes
        self.accel = (du - self.v * self.yaw_rate - h.antenna * self.yaw_rate ** 2,
                      dv + self.u * self.yaw_rate + h.antenna * dr)
        self.u += du * dt
        self.v += dv * dt
        self.yaw_rate += dr * dt
        self.yaw = math.remainder(self.yaw + self.yaw_rate * dt, math.tau)
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        vn = self.u * c - self.v * s + w.current_n
        ve = self.u * s + self.v * c + w.current_e
        self._center[0] += vn * dt
        self._center[1] += ve * dt
        self.n = self._center[0] + h.antenna * c
        self.e = self._center[1] + h.antenna * s
        self.vn = vn - h.antenna * self.yaw_rate * s
        self.ve = ve + h.antenna * self.yaw_rate * c
        self.amps = h.hotel_amps + h.max_amps * sum(
            _active(h, x) ** h.amps_exponent for x in self.command)
        for i in (0, 1):
            self.gps_error[i] = self._wander(self.gps_error[i], self.wander.size,
                                             self.wander.seconds, dt)
        self.time += dt

    def message(self) -> bytes:
        state = {
            "timestamp": self.time,
            "imu": {"gyro": [0.0, 0.0, self.yaw_rate],
                    "accel_body": [self.accel[0], self.accel[1], -G]},
            "position": [self.n + self.gps_error[0], self.e + self.gps_error[1], 0.0],
            "attitude": [0.0, 0.0, self.yaw],
            "velocity": [self.vn, self.ve, 0.0],
            "battery": {"voltage": self.volts, "current": self.amps},
        }
        return ("\n" + json.dumps(state) + "\n").encode()


def serve(boat: Boat, port: int = 9002, stop: threading.Event | None = None) -> None:
    """Answer ArduPilot's motor commands with boat motion, one step each."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(("127.0.0.1", port))
        sock.settimeout(0.2)
        last = None
        while stop is None or not stop.is_set():
            try:
                data, sender = sock.recvfrom(256)
            except TimeoutError:
                continue
            if len(data) != PACKET.size:
                continue
            magic, rate, frame, *pwm = PACKET.unpack(data)
            if magic != MAGIC or rate == 0:
                continue
            if last is not None and frame < last:
                boat.reset()
            if frame != last:
                boat.step(pwm[0], pwm[2], 1.0 / rate)
            last = frame
            sock.sendto(boat.message(), sender)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--current", type=float, nargs=2, default=(0, 0), metavar=("N", "E"))
    p.add_argument("--wind", type=float, nargs=2, default=(0, 0), metavar=("N", "E"))
    p.add_argument("--port", type=int, default=9002)
    a = p.parse_args()
    serve(Boat(water=Water(*a.current, *a.wind)), a.port)
