"""Try station-keeping settings quickly. Each experiments/NAME.param is one idea.

./mb experiment sim [NAME ...]   compare ideas in the simulator
./mb experiment sweep SETTING=A,B [SETTING=C,D ...]   try every combination
     --in CONDITION ...   calm gusts switch wind shifts current against chop, or all
                          (default: calm gusts switch)
     --quick              one recording per condition, for screening many ideas
./mb experiment score [LOG]      score the Loiter runs in a log (newest by default)
./mb experiment try NAME         put an idea on the disarmed boat
./mb experiment try baseline     put the boat back as it was
"""
import argparse
import itertools
import math
import os
import random
import shutil
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass
from multiprocessing import current_process
from pathlib import Path

import numpy as np
from pymavlink import mavutil

from tools.boat import PUSH_FILE, Push, Water, effort
from tools.params import ROOT, check, load, load_reference

FOLDER = ROOT / "experiments"
ORIGINAL = FOLDER / ".original.param"
LOGS = Path.home() / "Documents/QGroundControl/Telemetry"
LOITER = 5


def score(samples: list) -> dict:
    """samples: (time, meters from the mark, left command, right command), commands -1..1."""
    distance = sorted(s[1] for s in samples)
    seconds = samples[-1][0] - samples[0][0]
    change = sum(abs(b[2] - a[2]) + abs(b[3] - a[3]) for a, b in zip(samples, samples[1:])) / 2
    return {"seconds": seconds,
            "typical": distance[len(distance) // 2],
            "worst": distance[int(len(distance) * 0.95)],
            "jerk": 100 * change / seconds,
            "effort": 100 * sum(abs(s[2]) + abs(s[3]) for s in samples) / 2 / len(samples)}


def chop(seed: int) -> Push:
    """Short waves: a push that swings back and forth every 2-3 s. A GUESS."""
    rng = random.Random(seed)
    waves = [(rng.uniform(2, 3.2), rng.uniform(0, math.tau), rng.gauss(0, .3)) for _ in range(6)]
    size = 1 / math.sqrt(3)  # six waves add up to about the sizes below
    rows = []
    for k in range(1800):
        swing = [math.sin(math.tau * k * Push.STEP / period + phase) for period, phase, _ in waves]
        n = sum(x * math.cos(way) for x, (_, _, way) in zip(swing, waves))
        e = sum(x * math.sin(way) for x, (_, _, way) in zip(swing, waves))
        rows.append((8 * size * n, 8 * size * e, 1.2 * size * sum(swing[::2])))
    return Push(rows)


def shifting_wind(t: float) -> Water:
    """4 m/s, plus or minus 2, swinging 40 degrees either way over a minute or so."""
    speed, way = 4 + 2 * math.sin(t / 7), math.pi + 0.7 * math.sin(t / 11)
    return Water(wind_n=speed * math.cos(way), wind_e=speed * math.sin(way))


@dataclass
class Condition:
    what: str
    pushes: tuple             # recorded holds to repeat, or seeds for chop
    gusts: bool = False
    water: object = None      # seconds -> Water
    chop: bool = False
    entries: tuple = ()       # one list of (turn, throttle) per push

    def push(self, k: int) -> Push:
        return chop(k) if self.chop else Push.load(k, gusts=self.gusts)


ENTRIES = (((0, .6), (.5, .5), (0, -.5), (.6, 0)), ((-.5, .6), (0, .9), (-.6, 0), (.3, .4)))
CONDITIONS = {
    "calm": Condition("pool recording, gusts removed", (2, 3, 5)),
    "gusts": Condition("pool recording with your leaf blower", (2, 3, 4, 5), gusts=True),
    "switch": Condition("Manual to Loiter while moving or spinning, calm pool", (2, 3), entries=ENTRIES),
    "wind": Condition("5 m/s steady wind, an ESTIMATE", (2, 3), water=lambda t: Water(wind_n=-5)),
    "shifts": Condition("2-6 m/s wind that shifts, an ESTIMATE", (2, 3), water=shifting_wind),
    "current": Condition("0.3 m/s current, an ESTIMATE", (2, 3), water=lambda t: Water(current_e=0.3)),
    "against": Condition("5 m/s wind against 0.2 m/s current, an ESTIMATE", (2, 3),
                         water=lambda t: Water(current_n=0.2, wind_n=-5)),
    "chop": Condition("short waves, a GUESS", (1, 2), chop=True),
}
SHOWN = ("typical", "worst", "turn", "jerk", "amps")


def _job(job):
    from tools.loiter import simulate
    settings, condition, k = job
    c = CONDITIONS[condition]
    # One simulator slot per worker: ArduPilot runs out of ports above about 250
    instance = 100 + current_process()._identity[0] % 100
    try:
        return simulate(settings, f"experiment-{instance}", instance, c.push(k), water=c.water,
                        entries=c.entries[c.pushes.index(k)] if c.entries else ())
    except Exception as error:  # one bad idea must not lose the rest
        return str(error)[:100]


def run_all(ideas: dict, conditions: list, quick: bool = False) -> dict:
    """Results by (idea, condition, push). Every idea meets the same pushes."""
    if not PUSH_FILE.exists():
        raise SystemExit("No recorded push yet. Run: ./mb identify LOG --save")
    keys = [(n, c, k) for c in conditions for n in ideas
            for k in CONDITIONS[c].pushes[:1 if quick else None]]
    jobs = [(ideas[n], c, k) for n, c, k in keys]
    print(f"{len(jobs)} simulated runs of about 3 minutes ...", flush=True)
    with ProcessPoolExecutor(max(1, min(len(jobs), (os.cpu_count() or 4) - 1))) as pool:
        results = dict(zip(keys, pool.map(_job, jobs)))
    for folder in (ROOT / ".sim").glob("experiment-*"):
        shutil.rmtree(folder, ignore_errors=True)
    return results


def changes(results: dict, name: str, condition: str, measure: str) -> list:
    """Fractional change from baseline on each push."""
    return [r[measure] / results["baseline", c, k][measure] - 1
            for (n, c, k), r in results.items() if n == name and c == condition]


def failure(results: dict, name: str, condition: str):
    return next((r for (n, c, _), r in results.items()
                 if n in (name, "baseline") and c == condition and isinstance(r, str)), None)


def outside(results: dict, name: str, conditions: list) -> float:
    """Percent of time beyond the 0.5 m goal, averaged over conditions."""
    return float(np.mean([np.mean([r["outside"] for (n, d, _), r in results.items() if (n, d) == (name, c)])
                          for c in conditions]))


def overview(results: dict, ideas: dict, conditions: list) -> list:
    """One line per idea over all conditions, best first."""
    lines = []
    for name in ideas:
        if name == "baseline" or any(failure(results, name, c) for c in conditions):
            continue
        by = {m: [np.mean(np.log1p(changes(results, name, c, m))) for c in conditions] for m in SHOWN}
        # Half holding, 30% smoothness, 20% energy
        total = (0.2 * np.mean(by["typical"]) + 0.3 * np.mean(by["worst"])
                 + 0.15 * np.mean(by["turn"]) + 0.15 * np.mean(by["jerk"]) + 0.2 * np.mean(by["amps"]))
        bad = int(np.argmax(by["worst"]))
        lines.append((float(total), name, {m: math.expm1(np.mean(v)) for m, v in by.items()},
                      math.expm1(by["worst"][bad]), conditions[bad]))
    return sorted(lines, key=lambda x: x[0])


def compare(ideas: dict, conditions: list, quick: bool = False) -> dict:
    from tools.loiter import MEASURES
    ideas = {"baseline": {}, **ideas}
    results = run_all(ideas, conditions, quick)
    title = lambda m: MEASURES[m][0].replace("distance, ", "")
    wide = max(map(len, ideas)) + 2
    if len(ideas) <= 12:
        for c in conditions:
            print(f"\n{c}: {CONDITIONS[c].what}\n  {'':{wide}}"
                  + "".join(f"{title(m) + ' ' + MEASURES[m][1]:>20}" for m in SHOWN))
            for name in ideas:
                if failure(results, name, c):
                    continue
                line = f"  {name:{wide}}"
                for m in SHOWN:
                    value = np.mean([r[m] for (n, d, _), r in results.items() if (n, d) == (name, c)])
                    each = changes(results, name, c, m)
                    mean = np.mean(each)
                    agree = all(x > 0 for x in each) or all(x < 0 for x in each)
                    note = "" if name == "baseline" else f" {100 * mean:+.0f}%{'*' if agree and abs(mean) > .05 else ' '}"
                    line += f"{value:.2f}{note}".rjust(20)
                print(line)
        print("\n* = changed by more than 5%, in the same direction on every recording.")
    for name in ideas:
        for c in conditions:
            if bad := failure(results, name, c):
                print(f"{name}, {c}: failed: {bad}")
    if len(ideas) > 1:
        print(f"\nAll conditions together, change from baseline, best first\n  {'':{wide}}"
              + "".join(f"{title(m):>17}" for m in SHOWN) + "   beyond 0.5 m   worst case for 95% distance")
        if not any(failure(results, "baseline", c) for c in conditions):
            print(f"  {'baseline':{wide}}" + " " * 17 * len(SHOWN)
                  + f"{outside(results, 'baseline', conditions):12.0f}% of the time")
        for _, name, by, worst, where in overview(results, ideas, conditions):
            print(f"  {name:{wide}}" + "".join(f"{100 * by[m]:+16.0f}%" for m in SHOWN)
                  + f"{outside(results, name, conditions):12.0f}%     {100 * worst:+.0f}% in {where}")
    print("Lower is better throughout. Small differences may be luck.")
    return results


def sweep(pairs: list) -> dict:
    """["A=1,2", "B=3"] to every combination, named by its values."""
    choices = []
    for pair in pairs:
        name, _, values = pair.partition("=")
        try:
            choices.append([(name.upper(), float(v)) for v in values.split(",")])
        except ValueError:
            raise SystemExit(f"Expected SETTING=VALUE,VALUE but got {pair!r}") from None
    return {" ".join(f"{n}={v:g}" for n, v in combo): dict(combo)
            for combo in itertools.product(*choices)}


def runs(path: Path):
    """Each armed Loiter stretch in a telemetry log, as score() samples."""
    link = mavutil.mavlink_connection(str(path))
    samples, mark, position, active = [], None, None, False
    while (m := link.recv_match(type=["HEARTBEAT", "GLOBAL_POSITION_INT", "SERVO_OUTPUT_RAW"])):
        if m.get_srcSystem() != 1:
            continue
        kind = m.get_type()
        if kind == "HEARTBEAT" and m.get_srcComponent() == 1:
            now = m.custom_mode == LOITER and bool(m.base_mode & 128)
            if active and not now:
                if samples:
                    yield samples
                samples, mark = [], None
            active = now
        elif kind == "GLOBAL_POSITION_INT":
            position = m.lat / 1e7, m.lon / 1e7
        elif kind == "SERVO_OUTPUT_RAW" and active and position:
            mark = mark or position
            north = math.radians(position[0] - mark[0]) * 6378137
            east = math.radians(position[1] - mark[1]) * 6378137 * math.cos(math.radians(mark[0]))
            # output 1 is reversed on the boat
            samples.append((m._timestamp, math.hypot(north, east),
                            -effort(m.servo1_raw), effort(m.servo3_raw)))
    if samples:
        yield samples


def score_log(path: str | None) -> None:
    path = Path(path) if path else max(LOGS.glob("*.tlog"), key=os.path.getmtime)
    print(path.name, "\n   run  seconds  typical m  worst m   jerk  effort")
    found = 0
    for samples in runs(path):
        if samples[-1][0] - samples[0][0] >= 20:
            found += 1
            r = score(samples)
            print(f"  {found:4}{r['seconds']:9.0f}{r['typical']:11.2f}{r['worst']:9.2f}{r['jerk']:7.1f}{r['effort']:8.1f}")
    if not found:
        print("  no armed Loiter run of 20 s or more")


def try_on_boat(name: str) -> None:
    from tools.board import RADIO, USB, armed, connect, fetch, write
    link = connect(USB if os.path.exists(USB) else RADIO)
    if armed(link):
        raise SystemExit("Armed, or state unknown: nothing changed. Disarm first.")
    current = fetch(link)
    original = load(ORIGINAL) if ORIGINAL.exists() else {}
    idea = load(FOLDER / f"{name}.param")
    for setting in idea:  # remember how the boat was before any idea
        original.setdefault(setting, current[setting].param_value)
    wanted = {**original, **idea}  # undoes the previous idea too
    write(link, current, wanted)
    after = fetch(link)
    wrong = [s for s, v in wanted.items() if abs(after[s].param_value - v) > 1e-4]
    if wrong:
        raise SystemExit(f"Did not take: {wrong}")
    if name == "baseline":
        ORIGINAL.unlink(missing_ok=True)
    elif original:
        ORIGINAL.write_text("".join(f"{s},{v:.9g}\n" for s, v in original.items()))
    print(f"boat now has '{name}':", ", ".join(f"{s}={v:g}" for s, v in idea.items()) or "original settings")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("action", choices=["sim", "sweep", "score", "try"])
    parser.add_argument("names", nargs="*")
    parser.add_argument("--in", dest="conditions", nargs="+", choices=[*CONDITIONS, "all"],
                        default=["calm", "gusts", "switch"])
    parser.add_argument("--quick", action="store_true", help="one recording per condition")
    args = parser.parse_args()
    if "all" in args.conditions:
        args.conditions = list(CONDITIONS)
    if args.action == "sweep":
        if not args.names:
            raise SystemExit("Name at least one, for example: ./mb experiment sweep LOIT_RADIUS=0.5,0.75")
        ideas = sweep(args.names)
        reference = load_reference()
        problems = sorted({x for idea in ideas.values() for x in check(idea, reference)})
        if problems:
            raise SystemExit("\n".join(problems))
        compare(ideas, args.conditions, args.quick)
        return
    if args.action == "score":
        return score_log(args.names[0] if args.names else None)
    names = args.names or sorted(p.stem for p in FOLDER.glob("*.param") if not p.name.startswith("."))
    missing = [n for n in names if not (FOLDER / f"{n}.param").exists()]
    if missing:
        raise SystemExit(f"No such idea: {missing}")
    if args.action == "sim":
        compare({n: load(FOLDER / f"{n}.param") for n in names if n != "baseline"},
                args.conditions, args.quick)
        return
    if len(args.names) != 1:
        raise SystemExit("Name one idea, for example: ./mb experiment try smooth")
    try_on_boat(args.names[0])


if __name__ == "__main__":
    main()
