"""Read, combine and check ArduPilot settings files."""
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
REFERENCE = ROOT / ".tools" / "apm.pdef.json"
SETS = {
    "hardware": [ROOT / "config/markbot.param", ROOT / "config/hardware.param"],
    "sim": [ROOT / "config/markbot.param"],
}
# Outside ArduPilot's published range on purpose. The board came with 0.2, also below
# that range (0.5-2), and 0.1 made it weave less. Both long pond runs used it.
ON_PURPOSE = {"PSC_POS_P": 0.1}


def load(path: Path) -> dict[str, float]:
    settings: dict[str, float] = {}
    for number, line in enumerate(Path(path).read_text().splitlines(), 1):
        line = line.split("#")[0].strip()
        if not line:
            continue
        try:
            name, value = re.split(r"[,\s]+", line)
            value = float(value)
        except ValueError:
            raise ValueError(f"{path}:{number}: expected NAME,VALUE") from None
        if name in settings:
            raise ValueError(f"{path}:{number}: {name} is set twice")
        settings[name] = value
    return settings


def merge(paths) -> dict[str, float]:
    combined: dict[str, float] = {}
    for path in paths:
        combined.update(load(path))
    return combined


def load_reference(path: Path = REFERENCE) -> dict[str, dict]:
    groups = json.loads(Path(path).read_text())
    return {
        name.split(":")[-1]: info
        for group in groups.values() if isinstance(group, dict)
        for name, info in group.items() if isinstance(info, dict)
    }


def check(settings: dict[str, float], reference: dict[str, dict]) -> list[str]:
    """Return problems ArduPilot would accept silently or ignore."""
    problems = []
    for name, value in settings.items():
        info = reference.get(name)
        if info is None:
            if not name.startswith("SIM_"):
                problems.append(f"{name}: no such setting")
            continue
        if bits := info.get("Bitmask"):
            unknown = [b for b in range(32) if int(value) >> b & 1 and str(b) not in bits]
            if unknown:
                problems.append(f"{name}: unknown option bits {unknown}")
        elif values := info.get("Values"):
            if value not in {float(v) for v in values}:
                problems.append(f"{name}: {value:g} is not an allowed value")
        elif limits := info.get("Range"):
            if ON_PURPOSE.get(name) != value and not float(limits["low"]) <= value <= float(limits["high"]):
                problems.append(f"{name}: {value:g} is outside {limits['low']}-{limits['high']}")
    return problems


if __name__ == "__main__":
    reference = load_reference()
    failed = False
    for label, paths in SETS.items():
        problems = check(merge(paths), reference)
        failed |= bool(problems)
        print(f"{label}: {'OK' if not problems else 'PROBLEMS'}")
        for problem in problems:
            print("  " + problem)
    sys.exit(failed)
