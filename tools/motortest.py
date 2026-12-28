"""Spin one thruster briefly at low power: ./mb spin left|right [percent]

ArduPilot arms itself for a spin test, and arming needs a fence around the
boat. ./mb spin fence loads a temporary 100 m square around where it is now.
"""
import argparse
import math
import time

from pymavlink import mavutil

mav = mavutil.mavlink
# Rover's motor test numbers, and the output each one should drive
MOTORS = {"left": (3, "servo1_raw"), "right": (4, "servo3_raw")}
MAX_PERCENT = 20
SECONDS = 2
HALF_SIDE_M = 50


def bench_fence(link) -> None:
    """Replace the fence with a small square around the current position."""
    target = link.target_system, link.target_component
    link.mav.request_data_stream_send(*target, mav.MAV_DATA_STREAM_ALL, 4, 1)
    here = link.recv_match(type="GLOBAL_POSITION_INT", condition="GLOBAL_POSITION_INT.lat!=0",
                           blocking=True, timeout=20)
    if here is None:
        raise SystemExit("No position yet. The GPS needs a view of the sky.")
    north = math.degrees(HALF_SIDE_M / 6378137.0) * 1e7
    east = north / math.cos(math.radians(here.lat / 1e7))
    corners = [(1, 1), (1, -1), (-1, -1), (-1, 1)]
    kind = mav.MAV_MISSION_TYPE_FENCE
    link.mav.mission_count_send(*target, len(corners), kind)
    while True:
        m = link.recv_match(type=["MISSION_REQUEST", "MISSION_REQUEST_INT", "MISSION_ACK"],
                            blocking=True, timeout=10)
        if m is None:
            raise SystemExit("Fence upload timed out.")
        if getattr(m, "mission_type", kind) != kind:
            continue
        if m.get_type() == "MISSION_ACK":
            if m.type != mav.MAV_MISSION_ACCEPTED:
                raise SystemExit(f"Fence rejected ({m.type}).")
            return
        n, e = corners[m.seq]
        link.mav.mission_item_int_send(
            *target, m.seq, mav.MAV_FRAME_GLOBAL,
            mav.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION, 0, 1, len(corners), 0, 0, 0,
            round(here.lat + n * north), round(here.lon + e * east), 0, kind)


def spin(link, side: str, percent: int) -> dict:
    """Run one motor test. Returns ArduPilot's answer and how far each output moved from stop."""
    if not 0 < percent <= MAX_PERCENT:
        raise ValueError(f"percent must be 1 to {MAX_PERCENT}")
    number, _ = MOTORS[side]
    target = link.target_system, link.target_component
    link.mav.request_data_stream_send(*target, mav.MAV_DATA_STREAM_ALL, 10, 1)
    link.mav.command_long_send(*target, mav.MAV_CMD_DO_MOTOR_TEST, 0, number,
                               mav.MOTOR_TEST_THROTTLE_PERCENT, percent, SECONDS, 0, 0, 0)
    seen = {"result": None, "servo1_raw": 1500, "servo3_raw": 1500, "last": {}, "said": []}
    end = time.monotonic() + SECONDS + 2
    while time.monotonic() < end:
        m = link.recv_match(blocking=True, timeout=0.2)
        if m is None:
            continue
        kind = m.get_type()
        if kind == "COMMAND_ACK" and m.command == mav.MAV_CMD_DO_MOTOR_TEST:
            seen["result"] = m.result
        elif kind == "STATUSTEXT":
            seen["said"].append(m.text)
        elif kind == "SERVO_OUTPUT_RAW":
            for key in ("servo1_raw", "servo3_raw"):
                seen[key] = max(seen[key], getattr(m, key), key=lambda v: abs(v - 1500))
                seen["last"][key] = getattr(m, key)
    return seen


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("side", choices=[*MOTORS, "fence"])
    parser.add_argument("percent", type=int, nargs="?", default=10)
    parser.add_argument("--port", default="/dev/ttyACM0")
    args = parser.parse_args()
    link = mavutil.mavlink_connection(args.port, baud=57600, source_system=250)
    if not link.wait_heartbeat(timeout=15):
        raise SystemExit("No answer from the Pixhawk. Is another program using it?")
    if args.side == "fence":
        bench_fence(link)
        print("Temporary bench fence loaded. Load the real one before going on the water.")
        return
    seen = spin(link, args.side, args.percent)
    accepted = seen["result"] == mav.MAV_RESULT_ACCEPTED
    print("accepted" if accepted else f"REFUSED (result {seen['result']})", *seen["said"], sep="\n")
    if any("none selected" in text for text in seen["said"]):
        print("The fence only loads once there is a GPS position: wait a minute after power-up and retry.")
    print(f"furthest from stop: output 1 (left) {seen['servo1_raw']}, output 3 (right) {seen['servo3_raw']}")
    print(f"now at {seen['last'].get('servo1_raw')}, {seen['last'].get('servo3_raw')} (1500 = stop)")


if __name__ == "__main__":
    main()
