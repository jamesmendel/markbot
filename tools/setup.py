"""Set up everything the project needs, inside the project folder only.

Uses just the standard library so it runs on a machine without pip or a
compiler. Steps: python (default), simulator, firmware.
"""
import argparse
import hashlib
import json
import subprocess
import urllib.request
import zipfile
from io import BytesIO
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
TOOLS = ROOT / ".tools"

UV_URL = (
    "https://files.pythonhosted.org/packages/82/2e/"
    "71128f4d8235d7d82560f0c9ab305f26880a2122e4402f464dff7aae14f1/"
    "uv-0.14.0-py3-none-manylinux2014_x86_64.manylinux_2_17_x86_64.whl"
)
UV_SHA256 = "db600d1278ae358b79cad74f956e1e147a9d234303dbf67c2749bb9f0446bb66"


RELEASE = "4.7.3"
COMMIT = "d9c5097c3d8333435712ffed86bca8ce00c4bb46"
SOURCE = f"https://raw.githubusercontent.com/ArduPilot/ardupilot/{COMMIT}/"
BUILDS = "https://firmware.ardupilot.org/Rover/stable-4.7.3/"
REFERENCE_URL = "https://autotest.ardupilot.org/Parameters/Rover/apm.pdef.json"


def fetch(url: str) -> bytes:
    with urllib.request.urlopen(url, timeout=120) as response:
        return response.read()


def setup_python() -> None:
    uv = TOOLS / "uv-0.14.0"
    if not uv.exists():
        wheel = fetch(UV_URL)
        digest = hashlib.sha256(wheel).hexdigest()
        if digest != UV_SHA256:
            raise SystemExit(f"uv download does not match its known checksum: {digest}")
        with zipfile.ZipFile(BytesIO(wheel)) as archive:
            name = next(n for n in archive.namelist() if n.endswith("/scripts/uv"))
            TOOLS.mkdir(exist_ok=True)
            uv.write_bytes(archive.read(name))
        uv.chmod(0o755)
    subprocess.run([uv, "sync", "--project", ROOT], check=True)


    reference = TOOLS / "apm.pdef.json"
    if not reference.exists():
        reference.write_bytes(fetch(REFERENCE_URL))


def fetch_build(board: str, filename: str) -> Path:
    """Download a published build, only if it is exactly our pinned release.

    ArduPilot publishes no checksum, so the first download's is recorded in
    downloads.json and every later download must match it.
    """
    folder = TOOLS / f"rover-{RELEASE}" / board
    target = folder / filename
    if target.exists():
        return target
    version = fetch(f"{BUILDS}{board}/git-version.txt").decode()
    if COMMIT not in version:
        raise SystemExit(f"Published build is not our pinned {RELEASE}:\n{version}")
    data = fetch(f"{BUILDS}{board}/{filename}")
    digest = hashlib.sha256(data).hexdigest()
    record = ROOT / "downloads.json"
    known = json.loads(record.read_text()) if record.exists() else {}
    key = f"{RELEASE}/{board}/{filename}"
    if known.setdefault(key, digest) != digest:
        raise SystemExit(f"{key} does not match its recorded checksum")
    record.write_text(json.dumps(known, indent=2, sort_keys=True) + "\n")
    folder.mkdir(parents=True, exist_ok=True)
    target.write_bytes(data)
    return target


def setup_simulator() -> None:
    binary = fetch_build("SITL_x86_64_linux_gnu", "ardurover")
    (binary.parent / "rover.parm").write_bytes(
        fetch(SOURCE + "Tools/autotest/default_params/rover.parm"))
    binary.chmod(0o755)
    print(f"Simulator ready: {binary}")


def setup_firmware() -> None:
    firmware = fetch_build("Pixhawk6C", "ardurover.apj")
    fetch_build("Pixhawk6C", "ardurover_with_bl.hex")
    (firmware.parent / "uploader.py").write_bytes(
        fetch(SOURCE + "Tools/scripts/uploader.py"))
    print(f"Pixhawk firmware ready: {firmware}")


STEPS = {"python": setup_python, "simulator": setup_simulator, "firmware": setup_firmware}

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("step", nargs="?", default="python", choices=STEPS)
    STEPS[parser.parse_args().step]()
