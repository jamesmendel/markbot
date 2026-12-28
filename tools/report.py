"""Report how well the bot held station, from an ArduPilot .bin log."""
import argparse
import math
import re
from dataclasses import dataclass
from pathlib import Path

import numpy as np

LOITER, AUTO, GUIDED = 5, 10, 15


@dataclass
class Log:
    t: np.ndarray      # seconds
    lat: np.ndarray
    lon: np.ndarray
    modes: list        # (seconds, mode number)


def read_log(path: Path) -> Log:
    from pymavlink import DFReader
    reader = DFReader.DFReader_binary(str(path))
    rows, modes = [], []
    while (m := reader.recv_match(type=["GPS", "MODE"])) is not None:
        if m.get_type() == "MODE":
            modes.append((m.TimeUS / 1e6, int(m.ModeNum)))
        elif m.Status >= 3 and getattr(m, "I", 0) == 0:
            rows.append((m.TimeUS / 1e6, m.Lat, m.Lng))
    data = np.array(rows, dtype=float).reshape(-1, 3)
    return Log(data[:, 0], data[:, 1], data[:, 2], modes)


def offsets(lat, lon, lat0: float, lon0: float):
    """Meters north and east of a reference point."""
    k = math.radians(1) * 6378137.0
    return (lat - lat0) * k, (lon - lon0) * k * math.cos(math.radians(lat0))


def hold_segments(log: Log, settle: float = 30.0, target=None,
                  arrival: float = 5.0) -> list[np.ndarray]:
    """Sample indexes for each hold, skipping its first seconds.

    Loiter counts from when it starts. Auto and Guided count from when the bot
    first comes within `arrival` meters of the target, so they need a target.
    """
    if not len(log.t):
        return []
    ends = [t for t, _ in log.modes[1:]] + [log.t[-1] + 1]
    segments = []
    for (start, mode), end in zip(log.modes, ends):
        if mode in (AUTO, GUIDED) and target:
            r = np.hypot(*offsets(log.lat, log.lon, *target))
            arrived = np.flatnonzero((log.t >= start) & (log.t < end) & (r <= arrival))
            if not len(arrived):
                continue
            start = log.t[arrived[0]]
        elif mode != LOITER:
            continue
        segments.append(np.flatnonzero((log.t >= start + settle) & (log.t < end)))
    return [s for s in segments if len(s)]


def summarize(log: Log, segment: np.ndarray, target=None) -> dict:
    lat, lon = log.lat[segment], log.lon[segment]
    lat0, lon0 = target or (float(np.median(lat)), float(np.median(lon)))
    n, e = offsets(lat, lon, lat0, lon0)
    r = np.hypot(n, e)
    return {"seconds": float(log.t[segment][-1] - log.t[segment][0]), "n": n, "e": e,
            "median_m": float(np.median(r)), "p95_m": float(np.percentile(r, 95)),
            "max_m": float(r.max())}


def plot(results: list[dict], out: Path) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(1, len(results), figsize=(5 * len(results), 5), squeeze=False)
    for i, (ax, r) in enumerate(zip(axes[0], results), 1):
        ax.plot(r["e"], r["n"], linewidth=1)
        ax.plot(0, 0, "k+", markersize=12)
        ax.add_patch(plt.Circle((0, 0), r["p95_m"], fill=False, linestyle="--"))
        ax.set(title=f"Hold {i}: 95% within {r['p95_m']:.1f} m", xlabel="East (m)",
               ylabel="North (m)", aspect="equal")
    fig.tight_layout()
    fig.savefig(out, dpi=120)
    plt.close(fig)


def _target(text: str):
    if not re.fullmatch(r"-?[\d.]+,-?[\d.]+", text):
        raise argparse.ArgumentTypeError("use LAT,LON")
    return tuple(float(x) for x in text.split(","))


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("log", type=Path)
    p.add_argument("--target", type=_target, help="mark position as --target=LAT,LON")
    p.add_argument("--settle", type=float, default=30, help="seconds to skip per hold")
    p.add_argument("--out", type=Path)
    a = p.parse_args(argv)
    log = read_log(a.log)
    if not len(log.t):
        print("No GPS fix in this log.")
        return 1
    results = [summarize(log, s, a.target) for s in hold_segments(log, a.settle, a.target)]
    if not results:
        print(f"No hold longer than {a.settle:g} s in this log.")
        if a.target is None and any(mode in (AUTO, GUIDED) for _, mode in log.modes):
            print("The bot was in Auto or Guided. Give the mark position with --target=LAT,LON.")
        return 1
    if a.target is None:
        print("No --target given: distances are from the middle of the hold, "
              "so a hold in the wrong place will still look good.")
    for i, r in enumerate(results, 1):
        print(f"Hold {i}: {r['seconds']:.0f} s, median {r['median_m']:.1f} m, "
              f"95% within {r['p95_m']:.1f} m, max {r['max_m']:.1f} m")
    out = a.out or Path("reports") / (a.log.stem + ".png")
    out.parent.mkdir(parents=True, exist_ok=True)
    plot(results, out)
    print(f"Track plot: {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
