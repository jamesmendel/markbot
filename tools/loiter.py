"""Run and measure simulated Loiter. Shared by validate and experiment."""
import os
import tempfile

import numpy as np

from tools.boat import Push, Water
from tools.identify import read_run

SETTLE = 15.0
STEP = 0.1
GOAL = 0.5  # m, how close the boat should hold
# Settings that shape Loiter. Calibrations and wiring stay out of the simulator.
SHAPING = ("ATC_STR_", "ATC_SPEED_", "ATC_ACCEL", "ATC_DECEL", "ATC_BRAKE", "ATC_STOP",
           "ATC_TURN", "LOIT_", "MOT_SLEW", "MOT_THR", "MOT_THST", "MOT_STR", "MOT_SPD",
           "CRUISE_", "WP_", "TURN_", "EK3_POSNE", "EK3_VELNE", "GPS1_DELAY")
MEASURES = {"typical": ("distance, typical", "m"), "worst": ("distance, 95%", "m"),
            "outside": ("time beyond 0.5 m", "%"),
            "turn": ("turn rate, RMS", "°/s"), "period": ("swing period", "s"),
            "steer": ("steering command", "%"), "push": ("forward command", "%"),
            "jerk": ("motor jerk", "%/s"), "amps": ("current", "A")}


def measure(distance, turn, left, right, amps, step: float = STEP) -> dict:
    """Loiter behavior from evenly sampled signals. turn in rad/s, commands -1 to 1."""
    turn = np.asarray(turn) - np.mean(turn)
    power = abs(np.fft.rfft(turn * np.hanning(len(turn)))) ** 2
    rate = np.fft.rfftfreq(len(turn), step)
    band = (rate > 0.03) & (rate < 1)
    left, right = np.asarray(left), np.asarray(right)
    return {"typical": float(np.median(distance)), "worst": float(np.percentile(distance, 95)),
            "outside": 100 * float(np.mean(np.asarray(distance) > GOAL)),
            "turn": float(np.degrees(turn.std())),
            "period": float(power[band].sum() / (power[band] * rate[band]).sum()),
            "steer": 100 * float(np.mean(abs(left - right)) / 2),
            "push": 100 * float(np.mean(abs(left + right)) / 2),
            "jerk": 100 * float(np.mean(abs(np.diff(left)) + abs(np.diff(right)))) / 2 / step,
            "amps": float(np.mean(amps))}


def shaping(settings: dict) -> dict:
    """Only the settings that affect Loiter, from everything in a log."""
    return {n: v for n, v in settings.items() if n.startswith(SHAPING)}


def simulate(settings: dict, name: str, instance: int, push: Push | None = None,
             late: float = 0.0, length: float = 165.0, water=None, entries=()) -> dict:
    """Hold station in the simulator and measure it from the simulator's own log.

    settings are applied over config/markbot.param. late starts that many
    seconds into the push. water(seconds) gives wind and current.
    entries repeats the pool test instead: for each (turn, throttle), from -1 to 1,
    drive 6 s in Manual, switch to Loiter, hold 35 s. Measured from the switch.
    """
    from tools.sitl import LOITER, MANUAL, Sim
    os.environ["MARKBOT_INSTANCE"] = str(instance)
    with tempfile.NamedTemporaryFile("w", suffix=".param", delete=False) as f:
        f.writelines(f"{n},{v:.9g}\n" for n, v in settings.items())
    os.environ["MARKBOT_EXTRA_PARAMS"] = f.name
    try:
        with Sim(name, push=push) as sim:
            sim.load_fence((-60, -60), (-60, 60), (60, 60), (60, -60))
            sim.arm()
            sim.handset(ch6=1500)
            sim.wait(lambda: sim.mode == LOITER, 10, "loiter")
            start = sim.boat.time
            if push:
                push.start = start - late

            def blow():
                if water:
                    sim.boat.water = water(sim.boat.time - start)
            for turn, throttle in entries:
                sim.handset(ch6=1000)
                sim.wait(lambda: sim.mode == MANUAL, 10, "manual")
                sim.handset(ch1=round(1500 + 500 * turn), ch3=round(1500 + 500 * throttle))
                sim.watch(6, blow)
                sim.handset(ch1=1500, ch3=1500, ch6=1500)
                sim.wait(lambda: sim.mode == LOITER, 10, "loiter")
                sim.watch(35, blow)
            if not entries:
                sim.watch(length, blow)
            path = sim.logs()[-1]
        r = read_run(path)
        if entries:
            holds, settle = r.holds[-len(entries):], 0.5
            if len(holds) < len(entries):
                raise RuntimeError(f"only {len(holds)} of {len(entries)} switches to Loiter worked")
        else:
            holds, settle = r.holds[-1:], SETTLE
        t = np.concatenate([np.arange(h.start + settle, h.end, STEP) for h in holds])
        get = lambda x: np.interp(t, r.t, x)
        return measure(get(r.distance), get(r.turn), get(r.left), get(r.right), get(r.amps))
    finally:
        os.unlink(f.name)
        os.environ.pop("MARKBOT_EXTRA_PARAMS", None)
