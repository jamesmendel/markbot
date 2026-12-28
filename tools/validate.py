"""Does simulated Loiter behave like the real boat's?

./mb validate LOG    repeat each real hold in the simulator, with the settings
                     the boat had at that moment, and compare the behavior

The simulated boat gets the push recovered from that hold (./mb identify --save).
Its heading and start still differ, so this compares how the boat behaves
(distance, swing, motor work), not its path second by second.
"""
import argparse
import os
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from tools.boat import Push
from tools.identify import Run, read_run
from tools.loiter import MEASURES, SETTLE, STEP, measure, shaping, simulate


def real(run: Run, k: int) -> dict:
    hold = run.holds[k]
    t = np.arange(hold.start + SETTLE, hold.end, STEP)
    ok = np.interp(t, run.t, run.valid & run.armed) > 0.99
    get = lambda x: np.interp(t, run.t, x)[ok]
    return measure(get(run.distance), get(run.turn), get(run.left), get(run.right), get(run.amps))


def _job(args):
    settings, name, instance, hold, late, length = args
    try:
        return simulate(settings, name, instance, Push.load(hold), late, length)
    except Exception as error:
        return str(error)[:200]


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("log", type=Path)
    p.add_argument("--repeats", type=int, default=2, help="simulated runs per hold")
    a = p.parse_args(argv)
    run = read_run(a.log)
    if not run.holds:
        raise SystemExit("No armed Loiter of 30 s or more in this log.")
    jobs = [(shaping(hold.settings), f"validate-{k}-{n}", 40 + k * a.repeats + n,
             k + 1, 1.5 * n, min(hold.end - hold.start, 200))
            for k, hold in enumerate(run.holds) for n in range(a.repeats)]
    with ProcessPoolExecutor(max(1, min(len(jobs), (os.cpu_count() or 4) - 2))) as pool:
        results = list(pool.map(_job, jobs))
    pairs = []
    for k, hold in enumerate(run.holds):
        s, sims = hold.settings, results[k * a.repeats:(k + 1) * a.repeats]
        print(f"\nHold {k + 1}: radius {s['LOIT_RADIUS']:g} m, ramp {s['MOT_SLEWRATE']:g}, "
              f"accel {s['ATC_ACCEL_MAX']:g}")
        for bad in (x for x in sims if isinstance(x, str)):
            print("  simulation failed:", bad)
        sims = [x for x in sims if not isinstance(x, str)]
        if not sims:
            continue
        r = real(run, k)
        pairs.append((r, {m: np.mean([x[m] for x in sims]) for m in MEASURES}))
        print(f"  {'':20}{'real':>8}{'simulated':>14}")
        for m, (label, unit) in MEASURES.items():
            values = [x[m] for x in sims]
            print(f"  {label:20}{r[m]:8.2f}{np.mean(values):9.2f} ({min(values):.2f}-{max(values):.2f}) {unit}")
    if pairs:
        print("\nAverage simulated / real, all holds")
        for m, (label, _) in MEASURES.items():
            print(f"  {label:20}{np.mean([x[m] for _, x in pairs]) / np.mean([r[m] for r, _ in pairs]):6.2f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
