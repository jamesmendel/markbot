"""Put our settings on a Pixhawk, check them, or back up everything on it.

./mb settings          compare the board with our settings files
./mb settings load     write them, rebooting as needed, then check
./mb settings backup   save every setting, calibrations included, to config/backups/
"""
import argparse
import glob
import os
import time

from pymavlink import mavutil

from tools.params import ROOT, SETS, merge

mav = mavutil.mavlink
USB, RADIO = "/dev/ttyACM0", "/dev/ttyUSB0"


def connect(port: str):
    link = mavutil.mavlink_connection(port, baud=57600, source_system=250)
    if not link.wait_heartbeat(timeout=30):
        raise SystemExit(f"No answer on {port}. Is another program using it?")
    return link


def armed(link) -> bool:
    beat = link.recv_match(type="HEARTBEAT", condition=f"HEARTBEAT.autopilot!={mav.MAV_AUTOPILOT_INVALID}",
                           blocking=True, timeout=10)
    return beat is None or bool(beat.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED)


def fetch(link) -> dict:
    """Every setting on the board, as name -> PARAM_VALUE message."""
    target = link.target_system, link.target_component
    found, seen, total = {}, set(), None

    def collect(quiet: float) -> None:
        nonlocal total
        while (m := link.recv_match(type="PARAM_VALUE", blocking=True, timeout=quiet)):
            found[m.param_id] = m
            total = m.param_count
            if m.param_index < total:
                seen.add(m.param_index)
            if len(seen) >= total:
                return

    link.mav.param_request_list_send(*target)
    collect(3)
    for _ in range(5):  # ask again for any lost on the way
        missing = [i for i in range(total or 0) if i not in seen]
        if not missing:
            break
        for index in missing[:50]:
            link.mav.param_request_read_send(*target, b"", index)
        collect(1)
    if total is None or len(seen) < total:
        raise SystemExit("Could not read all settings. Try again, preferably over USB.")
    return found


def differences(current: dict, wanted: dict) -> dict:
    """Settings that are absent or different: name -> (wanted, on board or None)."""
    result = {}
    for name, value in wanted.items():
        have = current[name].param_value if name in current else None
        if have is None or abs(have - value) > 1e-4:
            result[name] = (value, have)
    return result


def write(link, current: dict, wanted: dict) -> int:
    """Set whatever differs and already exists. Returns how many were sent."""
    sent = 0
    for name, (value, have) in differences(current, wanted).items():
        if have is None:  # appears after a reboot
            continue
        for _ in range(3):
            link.mav.param_set_send(link.target_system, link.target_component,
                                    name.encode(), value, current[name].param_type)
            if link.recv_match(type="PARAM_VALUE", condition=f"PARAM_VALUE.param_id=='{name}'",
                               blocking=True, timeout=3):
                break
        sent += 1
    return sent


def reboot(link, port: str):
    link.mav.command_long_send(link.target_system, link.target_component,
                               mav.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 0, 1, 0, 0, 0, 0, 0, 0)
    time.sleep(1)
    link.close()
    print("rebooting, about 20 seconds...")
    # Sending anything while the bootloader runs can leave the board stuck in it.
    time.sleep(20)
    if port == USB:
        end = time.monotonic() + 30
        while not os.path.exists(port) or glob.glob("/dev/serial/by-id/*_BL_*"):
            if time.monotonic() > end:
                raise SystemExit("The board did not restart. Unplug its USB, plug it in, and retry.")
            time.sleep(1)
    return connect(port)


def load(link, port: str, wanted: dict):
    """Write settings until they all hold. Returns the link and what still differs."""
    for _ in range(3):
        if not write(link, fetch(link), wanted):
            break
        link = reboot(link, port)
    return link, differences(fetch(link), wanted)


def backup(current: dict) -> str:
    folder = ROOT / "config" / "backups"
    folder.mkdir(exist_ok=True)
    path = folder / time.strftime("board-%Y-%m-%d-%H%M%S.param")
    path.write_text("".join(f"{name},{current[name].param_value:.9g}\n" for name in sorted(current)))
    return str(path.relative_to(ROOT))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("action", nargs="?", default="verify", choices=["verify", "load", "backup"])
    parser.add_argument("--port", help=f"default: {USB} if present, else {RADIO} (radio)")
    args = parser.parse_args()
    port = args.port or (USB if os.path.exists(USB) else RADIO)
    wanted = merge(SETS["hardware"])
    link = connect(port)
    print("connected on", port)
    if args.action == "backup":
        current = fetch(link)
        print(f"saved {len(current)} settings to {backup(current)}")
        return
    if args.action == "load":
        if armed(link):
            raise SystemExit("Armed, or state unknown: nothing changed. Disarm first.")
        link, wrong = load(link, port, wanted)
    else:
        wrong = differences(fetch(link), wanted)
    for name, (value, have) in wrong.items():
        print(f"  {name}: should be {value:g}, board has {'nothing' if have is None else f'{have:g}'}")
    print(f"{len(wanted) - len(wrong)} of {len(wanted)} settings match")
    raise SystemExit(bool(wrong))


if __name__ == "__main__":
    main()
