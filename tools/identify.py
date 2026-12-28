"""Fit the boat's physics to a real log.

./mb identify LOG          fit, report the error on unseen data, compare
./mb identify LOG --save   also write config/hull.json, which the simulator uses

The logged motor commands are replayed through the same equations the simulator
uses, in short stretches that each start from the logged motion. The numbers are
adjusted until the simulated turning and speed follow the log.
"""
import argparse
import json
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np

from tools.boat import HULL_FILE, PUSH_FILE, Hull, Push, _active, accelerations, left_thrust, steady_thrust

STEP = 0.02      # s
STRETCH = 3.0    # s replayed at a time
TURN_NOISE = np.radians(4)  # what counts as a one-unit miss when fitting
SPEED_NOISE = 0.06
LOITER, MANUAL = 5, 0

# name: (always positive, typical guess, how far from it is still plausible)
FITTED = {
    "mass_side": (True, 35, .4), "yaw_inertia": (True, 3, .7), "thrust": (True, 25, .7),
    "reverse": (True, .8, .3), "left": (True, 1, .2),
    "off_center": (False, 0, .08), "exponent": (True, 1.7, .3),
    "deadband": (True, .06, .3), "lag": (True, .2, .7),
    "drag_u": (True, 4, 1), "drag_uu": (True, 20, 1), "drag_v": (True, 8, 1),
    "drag_vv": (True, 50, 1), "drag_r": (True, 1, 1), "drag_rr": (True, 3, 1),
    "side_center": (False, 0, .15), "antenna": (False, 0, .3),
}


@dataclass
class Hold:
    start: float
    end: float
    settings: dict      # every ArduPilot setting in force during it


@dataclass
class Run:
    """A log resampled to a fixed step. valid is False where data is missing."""
    t: np.ndarray
    left: np.ndarray        # commands, -1 to 1, as the propeller pushes
    right: np.ndarray
    yaw: np.ndarray         # rad, continuous
    turn: np.ndarray        # rad/s
    vn: np.ndarray          # m/s at the antenna
    ve: np.ndarray
    n: np.ndarray
    e: np.ndarray
    amps: np.ndarray
    distance: np.ndarray    # m from the mark, as ArduPilot saw it
    bearing: np.ndarray     # rad, direction to the mark (nearest logged value)
    valid: np.ndarray
    armed: np.ndarray
    holds: list


def _segments(times, limit=0.5):
    """Start and end of each stretch without a gap longer than limit."""
    breaks = np.flatnonzero(np.diff(times) > limit)
    return list(zip(times[np.r_[0, breaks + 1]], times[np.r_[breaks, len(times) - 1]]))


def read_run(path: Path) -> Run:
    from pymavlink import DFReader
    reader = DFReader.DFReader_binary(str(path))
    want = {"RCOU": ("C1", "C3"), "ATT": ("Yaw",), "IMU": ("GyrZ",),
            "XKF1": ("VN", "VE", "PN", "PE"), "BAT": ("Curr",), "NTUN": ("WpDist", "WpBrg")}
    rows = {k: [] for k in want}
    changes, modes, arms = [], [], []
    while (m := reader.recv_match(type=[*want, "PARM", "MODE", "ARM"])) is not None:
        kind, t = m.get_type(), m.TimeUS / 1e6
        if kind == "PARM":
            changes.append((t, m.Name, m.Value))
        elif kind == "MODE":
            modes.append((t, int(m.ModeNum)))
        elif kind == "ARM":
            arms.append((t, bool(m.ArmState)))
        elif getattr(m, "I", getattr(m, "C", getattr(m, "Inst", 0))) == 0:
            rows[kind].append((t, *(getattr(m, c) for c in want[kind])))
    data = {k: np.array(v, dtype=float).reshape(-1, len(want[k]) + 1) for k, v in rows.items()}
    if any(not len(v) for v in data.values()):
        raise SystemExit(f"{path}: missing {[k for k, v in data.items() if not len(v)]}")

    def settings_at(when):
        return {name: value for t, name, value in changes if t <= when}

    start = max(v[0, 0] for v in data.values())
    end = min(v[-1, 0] for v in data.values())
    t = np.arange(start, end, STEP)
    get = lambda kind, column: np.interp(t, data[kind][:, 0], data[kind][:, column])
    valid = np.zeros(len(t), bool)
    for a, b in _segments(data["RCOU"][:, 0]):
        valid |= (t >= a) & (t <= b)
    for kind in ("XKF1", "IMU", "ATT"):
        ok = np.zeros(len(t), bool)
        for a, b in _segments(data[kind][:, 0]):
            ok |= (t >= a) & (t <= b)
        valid &= ok
    final = settings_at(np.inf)

    def motor(column, output):
        # The log has the pulse after reversal; undo it to get the real push.
        sign = -1 if final.get(f"{output}_REVERSED") else 1
        pulse = data["RCOU"][:, column]
        value = np.where(pulse == 0, 0, sign * (pulse - 1500) / 400)
        return np.clip(np.interp(t, data["RCOU"][:, 0], value), -1, 1)

    armed = np.ones(len(t), bool)  # by default logging starts at arming
    if arms:
        armed[:] = not arms[0][1]  # state before the first recorded change
        for when, state in arms:
            armed[t >= when] = state
    holds = []
    for (a, mode), (b, _) in zip(modes, modes[1:] + [(end, None)]):
        inside = (t >= a) & (t < b) & valid & armed
        if mode == LOITER and inside.sum() * STEP > 30:
            holds.append(Hold(float(t[inside][0]), float(t[inside][-1]), settings_at(a)))
    nearest = np.clip(np.searchsorted(data["NTUN"][:, 0], t), 0, len(data["NTUN"]) - 1)
    bearing = np.radians(data["NTUN"][nearest, 2])
    yaw = np.unwrap(np.radians(data["ATT"][:, 1]))
    return Run(t, motor(1, "SERVO1"), motor(2, "SERVO3"),
               np.interp(t, data["ATT"][:, 0], yaw), get("IMU", 1),
               get("XKF1", 1), get("XKF1", 2), get("XKF1", 3), get("XKF1", 4),
               get("BAT", 1), get("NTUN", 1), bearing, valid, armed, holds)


def stretches(run: Run, seconds: float = STRETCH, every: float = 1.5) -> np.ndarray:
    """First sample of each usable stretch: no gaps, boat armed throughout."""
    size, hop = int(seconds / STEP), int(every / STEP)
    good = np.r_[0, np.cumsum(run.valid & run.armed)]
    starts = np.arange(0, len(run.t) - size, hop)
    return starts[good[starts + size] - good[starts] == size]


def replay(h: Hull, run: Run, starts: np.ndarray, seconds: float = STRETCH,
           push=None, torque=None) -> dict:
    """Simulate every stretch at once. Returns arrays [time step, stretch].

    push [2, step, stretch] in N north and east, and torque [step, stretch] in
    N m, add a disturbance.
    """
    size = int(seconds / STEP)
    index = starts + np.arange(size + 1)[:, None]
    left, right = run.left[index], run.right[index]
    wanted = np.stack([left_thrust(h, left), steady_thrust(h, right)])
    # Thrust at the start depends on the commands just before it
    motors = np.zeros((2, len(starts)))
    follow = STEP / (h.lag + STEP)
    for k in range(-50, 0):
        i = np.clip(starts + k, 0, None)
        motors += (np.stack([left_thrust(h, run.left[i]),
                           steady_thrust(h, run.right[i])]) - motors) * follow
    yaw, r = run.yaw[starts].copy(), run.turn[starts].copy()
    c, s = np.cos(yaw), np.sin(yaw)
    vn = run.vn[starts] + h.antenna * r * s
    ve = run.ve[starts] - h.antenna * r * c
    u, v = vn * c + ve * s, -vn * s + ve * c
    out = {k: np.empty((size, len(starts))) for k in ("turn", "yaw", "vn", "ve")}
    for k in range(size):
        motors += (wanted[:, k] - motors) * follow
        fn, fe = (0.0, 0.0) if push is None else push[:, k]
        du, dv, dr = accelerations(h, u, v, r, motors[0], motors[1],
                                   fn * c + fe * s, -fn * s + fe * c)
        if torque is not None:
            dr = dr + torque[k] / h.yaw_inertia
        u, v, r = u + du * STEP, v + dv * STEP, r + dr * STEP
        yaw = yaw + r * STEP
        c, s = np.cos(yaw), np.sin(yaw)
        out["turn"][k], out["yaw"][k] = r, yaw
        out["vn"][k] = u * c - v * s - h.antenna * r * s
        out["ve"][k] = u * s + v * c + h.antenna * r * c
    out["index"] = index[1:]
    return out


def _misses(h: Hull, run: Run, starts: np.ndarray) -> np.ndarray:
    o = replay(h, run, starts)
    thin = slice(None, None, 5)
    parts = [(o["turn"] - run.turn[o["index"]]) / TURN_NOISE,
             (o["vn"] - run.vn[o["index"]]) / SPEED_NOISE,
             (o["ve"] - run.ve[o["index"]]) / SPEED_NOISE]
    x = np.nan_to_num(np.concatenate([p[thin].ravel() for p in parts]), nan=50, posinf=50, neginf=-50)
    # Large misses (a hand or a pool wall) count less than their square
    return np.sign(x) * np.sqrt(2 * (np.sqrt(1 + np.minimum(abs(x), 50) ** 2) - 1))


def fit(run: Run, starts: np.ndarray, base: Hull | None = None, rounds: int = 40) -> Hull:
    """Damped least squares, with a mild pull toward plausible values."""
    base = base or Hull()
    names = list(FITTED)
    typical = np.array([np.log(g) if pos else g for pos, g, _ in FITTED.values()])
    spread = np.array([w for *_, w in FITTED.values()])

    def hull(x):
        x = typical + x * spread
        return replace(base, **{n: float(np.exp(a) if FITTED[n][0] else a) for n, a in zip(names, x)})

    pull = np.sqrt(len(starts)) * 0.5

    def total(x):
        return np.r_[_misses(hull(x), run, starts), pull * x]

    x, damping = np.zeros(len(names)), 1.0
    now = total(x)
    for _ in range(rounds):
        slope = np.stack([(total(x + d) - now) / 1e-3 for d in 1e-3 * np.eye(len(x))], axis=1)
        a, b = slope.T @ slope, slope.T @ now
        for _ in range(8):
            step = np.linalg.solve(a + damping * np.diag(np.diag(a)), -b)
            step = np.clip(step, -1, 1)
            new = total(x + step)
            if new @ new < now @ now:
                break
            damping *= 4
        else:
            break
        gain = 1 - (new @ new) / (now @ now)
        x, now, damping = x + step, new, max(damping / 5, 1e-6)
        if gain < 1e-5:
            break
    return hull(x)


def fit_current(h: Hull, run: Run) -> Hull:
    """Battery current: a constant plus a power of each motor's command."""
    ok = run.valid & run.armed
    x, y = (run.left[ok], run.right[ok]), run.amps[ok]
    best = None
    for exponent in np.arange(1.5, 4.01, 0.1):
        load = sum(_active(h, s) ** exponent for s in x)
        a = np.c_[np.ones(len(load)), load]
        found, *_ = np.linalg.lstsq(a, y, rcond=None)
        miss = float(((a @ found - y) ** 2).sum())
        if best is None or miss < best[0]:
            best = miss, exponent, found
    _, exponent, (hotel, full) = best
    return replace(h, hotel_amps=float(hotel), max_amps=float(full), amps_exponent=float(exponent))


def errors(h: Hull, run: Run, starts: np.ndarray, seconds: float = STRETCH) -> dict:
    """Typical (RMS) miss over the stretches, and how much the boat really moved."""
    o = replay(h, run, starts, seconds)
    i = o["index"]
    rms = lambda x: float(np.sqrt(np.mean(np.square(x))))
    turned = run.yaw[i[-1]] - run.yaw[i[0]]
    return {"turn_rate": np.degrees(rms(o["turn"] - run.turn[i])),
            "turn_rate_moved": np.degrees(rms(run.turn[i])),
            "heading": np.degrees(rms(o["yaw"][-1] - run.yaw[i[-1]])),
            "heading_moved": np.degrees(rms(turned)),
            "speed": rms(np.hypot(o["vn"] - run.vn[i], o["ve"] - run.ve[i])),
            "speed_moved": rms(np.hypot(run.vn[i], run.ve[i]))}


def recover_push(h: Hull, run: Run, smooth: float = 0.25) -> np.ndarray:
    """Push the motors and drag do not explain: rows of N north, N east, N m.

    Works backwards from the logged motion. smooth is in seconds; shorter
    follows gusts more closely but turns sensor noise into push.
    """
    k = np.arange(-int(3 * smooth / STEP), int(3 * smooth / STEP) + 1) * STEP
    k = np.exp(-(k / smooth) ** 2 / 2)
    soft = lambda x: np.convolve(np.pad(x, len(k) // 2, mode="edge"), k / k.sum(), "valid")
    motors = np.zeros((2, len(run.t)))
    follow, now = STEP / (h.lag + STEP), np.zeros(2)
    wanted = np.stack([left_thrust(h, run.left), steady_thrust(h, run.right)])
    for i in range(len(run.t)):
        now = now + (wanted[:, i] - now) * follow
        motors[:, i] = now
    c, s, r = np.cos(run.yaw), np.sin(run.yaw), soft(run.turn)
    vn = soft(run.vn) + h.antenna * r * s
    ve = soft(run.ve) - h.antenna * r * c
    u, v = vn * c + ve * s, -vn * s + ve * c
    du, dv, dr = accelerations(h, u, v, r, soft(motors[0]), soft(motors[1]))
    # Forward and sideways force that would have produced the logged motion
    fu = (np.gradient(u, STEP) - du) * h.mass
    fv = (np.gradient(v, STEP) - dv) * h.mass_side
    torque = (np.gradient(r, STEP) - dr) * h.yaw_inertia
    push = np.stack([fu * c - fv * s, fu * s + fv * c, torque])
    limit = np.array([[10.0], [10.0], [5.0]])  # gaps in the log give nonsense
    return np.where(run.valid, np.clip(push, -limit, limit), 0)


def hold_pushes(h: Hull, run: Run) -> list:
    """The push during each hold, one row every Push.STEP seconds."""
    push, every = recover_push(h, run), round(Push.STEP / STEP)
    inside = [(run.t >= x.start) & (run.t < x.end) & run.valid & run.armed for x in run.holds]
    return [np.round(push[:, i][:, ::every].T, 3).tolist() for i in inside]


def without_gusts(rows) -> list:
    """The same push with sustained gusts (the leaf blower) taken out.

    A gust is a push that keeps one direction for seconds. Below 1 N it counts
    as background, above 2 N it is all gust, with a gradual change between.
    """
    push = np.array(rows, dtype=float)
    k = np.exp(-(np.arange(-45, 46) * Push.STEP / 1.5) ** 2 / 2)
    k /= k.sum()
    steady = np.stack([np.convolve(np.pad(x, 45, mode="edge"), k, "valid") for x in push[:, :2].T])
    gust = np.clip(np.hypot(*steady) - 1, 0, 1)
    push[:, :2] -= (steady * gust).T
    push[:, 2] *= 1 - gust
    return np.round(push, 3).tolist()


def split(run: Run, unseen: tuple) -> tuple:
    """Stretches for fitting, and those touching the unseen holds."""
    starts = stretches(run)
    a, b = run.t[starts], run.t[starts] + STRETCH
    test = np.zeros(len(starts), bool)
    for k in unseen:
        test |= (b > run.holds[k].start) & (a < run.holds[k].end)
    return starts[~test], starts[test]


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("log", type=Path)
    p.add_argument("--save", action="store_true")
    p.add_argument("--unseen", type=int, nargs="*", metavar="HOLD",
                   help="holds kept out of the fit (default: the last two)")
    a = p.parse_args(argv)
    run = read_run(a.log)
    if len(run.holds) < 2 and a.unseen is None:
        raise SystemExit("Needs at least two holds, to fit on one and check on another.")
    unseen = tuple(k - 1 for k in a.unseen) if a.unseen else (len(run.holds) - 2, len(run.holds) - 1)
    train, test = split(run, unseen)
    print(f"{len(run.holds)} holds; fitting on {len(train)} stretches of {STRETCH:g} s, "
          f"checking on {len(test)} from holds {[k + 1 for k in unseen]}")
    h = fit_current(fit(run, train), run)
    print(f"\n{'error on unseen holds':24}{'turn rate':>11}{'heading':>10}{'speed':>11}")
    for name, hull in (("original guesses", Hull()), ("fitted", h)):
        r = errors(hull, run, test)
        print(f"{name:24}{r['turn_rate']:7.1f} °/s{r['heading']:9.0f}°{r['speed']:7.3f} m/s")
    print(f"{'(actual motion)':24}{r['turn_rate_moved']:7.1f} °/s{r['heading_moved']:9.0f}°{r['speed_moved']:7.3f} m/s\n")
    for name, value in h.as_dict().items():
        print(f"  {name:18}{value:9.3f}{'' if name in FITTED or 'amps' in name else '   (assumed)'}")
    pushes = hold_pushes(h, run)
    print("\nPush the motors do not explain (gusts, slosh, some model error):")
    for k, rows in enumerate(pushes, 1):
        size = np.hypot(*np.array(rows)[:, :2].T)
        removed = np.array(rows)[:, :2] - np.array(without_gusts(rows))[:, :2]
        blowing = 100 * np.mean(np.hypot(*removed.T) > 0.5)
        print(f"  hold {k}: typical {np.median(size):.1f} N, 95% below {np.percentile(size, 95):.1f} N, "
              f"sustained gusts {blowing:.0f}% of the time")
    if a.save:
        HULL_FILE.write_text(json.dumps({
            "source": f"tools/identify.py on {a.log.name}, holds {[k + 1 for k in unseen]} kept out",
            "unseen_error": {k: round(v, 4) for k, v in errors(h, run, test).items()},
            "hull": {k: round(v, 5) for k, v in h.as_dict().items()}}, indent=2) + "\n")
        PUSH_FILE.write_text(json.dumps({"source": a.log.name, "columns": "N north, N east, N m",
                                         "step": Push.STEP, "holds": pushes,
                                         "calm": [without_gusts(x) for x in pushes]}) + "\n")
        print(f"\nSaved {HULL_FILE} and {PUSH_FILE}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
