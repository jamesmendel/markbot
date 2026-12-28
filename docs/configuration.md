# ArduPilot Configuration

Target: **ArduPilot Rover 4.7.3** on Pixhawk 6C, the current stable release. Names and values below were checked on Dec 21, 2026 against the 4.7.3 source and ArduPilot's published parameter list. The simulator accepts every shared setting and the failure behavior has been tested there. **Nothing has been run on hardware yet**, and `config/hardware.param` cannot be tested in the simulator. The files to load are `config/markbot.param` and `config/hardware.param`; this page explains them.

## Corrections to the handoff

| Handoff | Problem | Use instead |
|---|---|---|
| `BRD_SAFETYENABLE=0` | This name no longer exists. The current setting defaults to on for boards like ours, and we have no safety button, so the motors could stay locked. | `BRD_SAFETY_DEFLT=0` |
| `PRX1_TYPE=5` | This declares a LiDAR we are not installing. The simulated boat still armed with it set, but ArduPilot can refuse to arm if a declared sensor sends no data. | `PRX1_TYPE=0` until LiDAR is fitted |
| `FENCE_TYPE=6`, described as "polygon" | 6 means polygon **and** a circle around home. The circle can trigger on its own. | `4` for polygon only, or keep `6` and set `FENCE_RADIUS` deliberately |
| Boat type not mentioned | The default is a ground rover. | `FRAME_CLASS=2` |
| End-of-mission behavior not mentioned | The default is Hold: in simulation the bot reached the mark, stopped its motors and drifted 76 m. | `MIS_DONE_BEHAVE=1` (Loiter), or end the mission with an unlimited loiter |

## Baseline

### Vehicle and motors

| Setting | Value | Purpose |
|---|---|---|
| `FRAME_CLASS` | 2 | Boat |
| `SERVO1_FUNCTION` | 73 | Output 1 = left throttle |
| `SERVO3_FUNCTION` | 74 | Output 3 = right throttle |
| `MOT_PWM_TYPE` | 0 | Normal PWM; 1500 µs = stop. Confirm ESC endpoints on the bench |
| `BRD_SAFETY_DEFLT` | 0 | No safety button fitted |

### Navigation

| Setting | Value | Purpose |
|---|---|---|
| `WP_SPEED` | 1 | ~1 m/s cap in autonomous modes, Loiter included |
| `WP_RADIUS` | 1 | Arrival distance for marks sent by radio, held up to 1 m short. Reached every point sent at the pond, but there was no current: see [findings](software.md#findings-dec-26-simulated-not-yet-tried-on-the-boat). Does not affect switching from Manual to Loiter |
| `WP_PIVOT_ANGLE`, `WP_PIVOT_DELAY` | 20, 2 | Turn on the spot when more than 20 degrees off, then wait 2 s. Without this it drove a wide arc into the pool wall |
| `PSC_POS_P` | 0.1 | Gentler pull back to its line |
| `MOT_THR_MAX` | 60 | Throttle limit in percent. **Does not limit steering**: in the simulator a full-stick turn still drove the motors to 1900/1100 µs, so it does not by itself protect the 20 A fuses |
| `LOIT_RADIUS` | 1 | Distance the bot may drift before correcting. At the pond with the gentle settings below: mostly within 0.8-1.2 m |
| `MOT_SLEWRATE`, `ATC_ACCEL_MAX` | 30, 0.5 | Gentle motor ramping, less jerky than the radius change alone |
| `LOIT_SPEED_GAIN` | 0.1 | How firmly it returns once outside the radius. Low on purpose: boats sail right up to it |
| `ATC_STR_RAT_MAX`, `ATC_STR_ACC_MAX`, `ATC_STR_ANG_P` | 12, 15, 1 | Slow turns, for the same reason. The defaults (120, 2 for the first and last) reacted violently on the water |
| `ATC_STR_RAT_P`, `ATC_STR_RAT_I` | 0.6, 0.05 | Steering gains to match |
| `ATC_SPEED_P`, `MOT_THST_ASYM` | 0.5, 1.5 | From `hold-tight` |
| `LOIT_TYPE` | 0 (default), to test | Bow or stern toward the target, whichever is closer |
| `MIS_DONE_BEHAVE` | 1 | Hold station when the mission ends |
| `COMPASS_ORIENT` | Auto-detect; fallback 6 | 6 = rotated 270° |

### Radios

| Setting | Value | Purpose |
|---|---|---|
| `SERIAL1_PROTOCOL` | 2 | MAVLink 2 to RFD900x on TELEM1. Match the baud rate to the modem |
| `SERIAL2_PROTOCOL` | 23 | ELRS receiver on TELEM2 |
| `RSSI_TYPE` | 3 | Signal strength from the receiver |
| `RC_OPTIONS` | Add 8192 | ELRS baud rate (bit 13). Add to the existing value; do not replace it |
| `RC5_OPTION` | 153 | Arm switch (provisional channel) |
| `MODE_CH` | 6 | Mode switch: Manual, Loiter, Auto (provisional) |
| `RC7_OPTION` | 31 | Emergency motor stop (provisional channel) |

### Fence and failsafes

| Setting | Value | Purpose |
|---|---|---|
| `FENCE_ENABLE` | 1 | Fence on |
| `FENCE_TYPE` | 4 | Polygon only |
| `FENCE_MARGIN` | 10 | Meters |
| `FENCE_ACTION` | 6 | Keep station; stop if it cannot |
| `FENCE_OPTIONS` | 4 | Warn when inside the margin |
| `AVOID_BEHAVE` | 1 | Stop rather than slide along an obstacle |
| `BATT_FS_LOW_ACT` | 6 | Low battery: keep station |
| `BATT_FS_CRT_ACT` | 2 | Critical battery: stop motors |
| `BATT_LOW_MAH`, `BATT_CRT_MAH` | 15000, 7500 (30%, 15%) | **Estimates.** Main trigger, because LiFePO4 voltage stays nearly flat. Only right if the pack was full at power-on |
| `BATT_LOW_VOLT`, `BATT_CRT_VOLT` | 12.2, 11.8 | **Estimates.** Backup trigger |
| `FS_THR_ENABLE`, `FS_ACTION` | 1, 1 | Lost handset signal: return home, meaning where it was last armed. Not yet tested on the water |
| `RTL_SPEED` | 0.3 | Speed on the way home |
| `FS_EKF_ACTION` | 1 | Position lost: stop, because it cannot keep station blind |
| `FS_GCS_ENABLE`, `FS_GCS_TIMEOUT` | 1, 20 | Ground station silent for 20 s: return home. Tested at the pond Dec 27. Only counts once one has been heard since power-on |
| `MAV_GCS_SYSID`, `MAV_GCS_SYSID_HI` | 245, 255 | System IDs that count as a ground station. Each must send a heartbeat every second |

## Sources

- [Rover parameter list](https://ardupilot.org/rover/docs/parameters.html)
- [Pixhawk 6C stable firmware](https://firmware.ardupilot.org/Rover/stable/Pixhawk6C/)
- [Ready-built simulator, same release](https://firmware.ardupilot.org/Rover/stable/SITL_x86_64_linux_gnu/)
