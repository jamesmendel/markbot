# Software

Everything installs inside this folder. Run `./mb` to list the commands.

**Status, Dec 26, 2026:** the simulated boat is fitted to a real pool log (`logs/log0015.BIN`). All quick tests and simulated scenarios pass.

| Path | Purpose |
|---|---|
| `config/markbot.param` | Settings shared by the simulator and the Pixhawk |
| `config/hardware.param` | Extra settings for the real Pixhawk only |
| `config/sim.param` | Simulator only: puts back the real boat's gains |
| `config/hull.json`, `config/pool_push.json` | Fitted boat, and the pushes recovered from each real hold |
| `tools/boat.py` | Boat physics: thrust, motor lag, drag, current, wind |
| `tools/identify.py` | Fits the physics to a log |
| `tools/validate.py`, `tools/loiter.py` | Compare simulated and real Loiter |
| `tools/experiment.py` | Compare Loiter settings |
| `tools/live.py`, `web/sim.html` | Live simulator in the browser |
| `tools/tune.py`, `web/tune.html` | Tune the real boat over the radio |
| `tools/sitl.py` | Runs ArduPilot against that boat and operates it |
| `tools/radio.py`, `config/radio/` | Telemetry radio settings, and saved copies |
| `tools/report.py` | Measures station-keeping from a log |
| `tests/` | Quick tests, and `test_sim_*` for simulated scenarios |

## Simulator

```bash
./mb setup simulator
```

```bash
./mb simtest
```

It takes under a minute. The scenarios run in a 0.3 m/s current and 3 m/s wind: drive to the mark and hold; move to a new position sent from shore; breach the fence; run low, then critical, on battery; lose the handset; emergency stop.

We supply our own boat physics because ArduPilot's boat model has no wind, current or drift. A boat with stopped motors would look as if it were holding station.

### Live view

```bash
./mb sim
```

```bash
./mb sim --replay logs/log0015.BIN --hold 4
```

Drive, hold, move the mark, stop the motors, add wind and change Loiter settings while it runs. The replay shows the real boat in red beside the simulated one. "Save idea" writes the changed settings to `experiments/`.

### Tuning Loiter

```bash
./mb experiment sim
```

```bash
./mb experiment sweep ATC_STR_RAT_I=0,0.1 LOIT_RADIUS=0.5,0.75 --in calm gusts wind current
```

Every setting meets the same pushes, recovered from the real holds: with the leaf blower gusts (`gusts`) and without them (`calm`). `switch` repeats the pool test: drive in Manual, then switch to Loiter while still moving. Wind, current and chop are estimates. `--in all` runs every condition and `--quick` screens many ideas. A `*` means every recording agreed.

### How far to trust it

Measured Dec 26 with the settings the boat had in each hold:

| | Simulated compared with real, average of 5 holds |
|---|---|
| Distance from mark (typical, 95%) | 2%, 5% more |
| Swing period | 5% longer |
| Turn rate | 9% more |
| Steering and forward command | 17%, 25% more |
| Current | 42% more |

Trust the direction and rough size of a change, not the exact current draw. The push contains some model error. Not measured at all: real wind, current, chop, speeds above about 0.8 m/s, and compass interference. A log fixes force relative to weight, so the 28 kg weight is assumed; weigh the boat to pin it down.

After a new log, refit and check. Fitting keeps the last two holds aside to measure its error:

```bash
./mb identify logs/NEW.BIN --save
```

```bash
./mb validate logs/NEW.BIN
```

### Findings, Dec 26 (simulated, not yet tried on the boat)

- **`ATC_STR_RAT_I` 0.2 causes most of the side-to-side swinging.** At 0, swinging falls 37-52% and current about 55% at the same hold distance, in calm and gusts. In 0.3 m/s current (an estimate) the worst drift grows about 20%. To try: `experiments/no-steer-i.param`.
- **Candidates for a 0.5 m hold**, as time spent beyond 0.5 m, averaged over nine conditions (calm, gusts, Manual to Loiter, wind, shifting wind, current, wind against current, chop, strong wind and current):

  | Boat model | Now | `no-steer-i` | `hold-tight` | `hold-tight-plus` |
  |---|---|---|---|---|
  | Fitted | 58% | 56% | 7% | 6% |
  | Laggy motors, even thrusters | 61% | 50% | 10% | 9% |
  | Heavy, weak, twice the wind area | 78% | 64% | 32% | 31% |
  | Full-strength reverse, even thrusters | 55% | 54% | 7% | 5% |

  Current about halves on the fitted boat (less on the heavy one). Neither holds a heavy, weak boat in 8 m/s wind across 0.4 m/s current. `LOIT_TYPE` 1 and 2 were worse overall; lower `LOIT_SPEED_GAIN` and `ATC_STR_RAT_FF` 0 held worse in gusts.
- **One switch to Loiter was refused** ("EKF variance") in the stress tests. It did not recur in 320 repeats, with old or new settings. Confirm the mode after switching.
- **A mark sent by radio can lose the boat in a current.** The boat holds where it "arrives" (`WP_RADIUS`, 2 m), so up to 2 m short. If it stalls just outside that distance it never starts holding, and drifts away. Moves that ended more than 5 m off, out of 20 (calm, wind, currents of 0.15-0.4 m/s):

  | `WP_RADIUS` | Now | `hold-tight` |
  |---|---|---|
  | 0.5 | 11 | 1 |
  | 1 | 9 | 0 |
  | 2 | 6 | 0 |

  Until `hold-tight` is proven on the water, switch to Loiter once the boat arrives. Switching from Manual to Loiter is not affected.
- **Earlier `./mb experiment` results are void.** Until Dec 26 the simulator ran a steering feed-forward of 0.75 where the boat has 0.2, and speed P of 0.1 where it has 0.2.
- **Open:** the fit makes the left thruster about 40% stronger and the simulated boat curves right at equal throttle. To check: Manual, equal throttle, 10 s in open water.

### Tuning page for the real boat

```bash
./mb tune
```

```bash
./mb tune --practice
```

Shows the boat against the mark it is holding, and sends Loiter settings over the ground radio. `--practice` is the same page on a simulated boat. Close QGroundControl first: only one program can use the radio.

- **Sends only while the boat is disarmed or holding in Loiter.** If the mode changes partway, it stops and lists what took. "Back to previous" works in any mode.
- **It cannot arm, drive, change mode or move the mark.** Keep the handset in hand: a change acts at once. If it goes wrong, switch to Manual, then press Back to previous.
- **Settings stay on the boat after a restart.** `./mb experiment try baseline` also undoes changes made here.
- **Each hold and each change gets its own result row.** The first 10 seconds are left out. Results and telemetry are saved as `logs/tune-DATE.csv` and `.tlog`.
- **Distance is the boat's own GPS estimate.** GPS drift does not show.
- Jerk is measured 5 times a second here, so compare it only with other rows on this page.

Tested Dec 27 against the simulator and a pretend serial port, including dropouts and unplugging. Not yet used with the real radio. [Design](superpowers/specs/2026-12-27-tuning-page-design.md).

### Next pool session

Same routine as before: Manual, then Loiter. Hold at least 90 s each time, half calm and half with the blower, and confirm the mode changed.

1. Each thruster alone at the same throttle, then both equal for 10 s: settles whether port is stronger.
2. `./mb experiment try baseline`, hold. (Or do steps 2-6 from `./mb tune`, without disarming.)
3. `./mb experiment try no-steer-i`, hold.
4. `./mb experiment try hold-tight`, hold.
5. `./mb experiment try hold-tight-plus`, hold.
6. `./mb experiment try baseline`, hold again, to see how much conditions drifted.

Then run `./mb validate` on the log. If the simulated and real changes agree, copy the winner into `config/markbot.param`.

## First hardware bench session

Remove the props or keep the thrusters disconnected until step 7.

1. Allow this computer to use USB serial devices, then log out and back in:

   ```bash
   sudo usermod -aG dialout $USER
   ```

2. Stop ModemManager, which can interfere with a Pixhawk. Skip this if the computer uses a cellular modem:

   ```bash
   sudo systemctl disable --now ModemManager
   ```

3. Flash ArduPilot Rover 4.7.3 with QGroundControl ([steps below](#qgroundcontrol)). A Pixhawk that ships with PX4 needs no special first-time procedure. `./mb setup firmware` then `./mb flash` is the command-line alternative.

4. Close QGroundControl (only one program can use the USB port), then run `./mb settings load` ([details](#putting-the-settings-on-a-board)). By hand instead: run `./mb connect`. Load both files, reboot, and load both again: some settings appear only after others are on.

   ```text
   param load config/markbot.param
   param load config/hardware.param
   reboot
   ```

   After `reboot`, press Ctrl+C and wait 20 seconds before connecting again. Every power-up spends about 5 seconds in the bootloader (USB name `PX4 BL FMU v6C`), and connecting during that time can leave the board stuck there. To recover, unplug the USB, plug it back in, and wait.

5. Calibrate the accelerometer, compass and handset. Check the battery voltage against a multimeter.
6. Radios: bind the handset and RP1 (matching ExpressLRS versions and binding phrase), and confirm channels 5, 6 and 7 do what the settings expect. Check that RFD900x is at 57600 baud.
7. With thrusters in a bucket, confirm left and right are not swapped, forward is forward, and 1500 µs is stopped. With the thruster under water, run `./mb spin fence` once (arming needs a fence), then `./mb spin left` or `./mb spin right`: 10% for 2 seconds.
8. Test the emergency stop. Then **disconnect the thrusters**, and turn the handset off while armed to confirm the bot goes to Loiter. Loiter can spin the motors, and on a bench the bot cannot move to satisfy it.
9. Copy the `.bin` log from the SD card and run `./mb report LOG --target=LAT,LON`. Without the mark position it cannot measure a mission hold, or notice a hold in the wrong place.

**Operating note:** wait for a position fix before selecting Loiter or Auto. Without one ArduPilot refuses the change, stays in the old mode, and does not try again until the switch is moved. Confirm the mode on the ground station.

**Arming needs a fence and a position.** The simulated boat refused to arm until its fence was loaded. For bench arming, work under open sky and load a temporary fence around the bench.

## Putting the settings on a board

After flashing, or to check nothing has drifted (use USB, or the radio if USB is unplugged; close QGroundControl first):

```bash
./mb settings load
```

```bash
./mb settings
```

```bash
./mb settings backup
```

`load` writes `config/markbot.param` and `config/hardware.param`, reboots as needed and checks the result. It refuses while armed. Plain `./mb settings` only compares.

The settings files do **not** hold calibrations (accelerometer, level, compass, handset). Flashing normally keeps what is on the board. `backup` saves every setting, calibrations included, to `config/backups/`; to restore that same board, run `./mb connect` and `param load config/backups/<file>`. A different board must be calibrated itself, never restored from another's backup.

## Telemetry radio settings

For the RFD900x radio plugged into this computer (`/dev/ttyUSB0`). Close QGroundControl first. Telemetry stops while a command runs, so do not use this while the boat is driving.

```bash
./mb radio
```

```bash
./mb radio save
```

```bash
./mb radio set TXPOWER=20
```

```bash
./mb radio load config/radio/FILE.param --dry-run
```

- **Changes** are checked against the radio's own limits, shown, and confirmed before writing. The radio then restarts and the values are read back. If the radio refuses one, none are stored.
- **`--remote`** acts on the boat's radio through the link. It works with every command.
- **Settings marked `both`** must match on the two radios, or they lose each other. Change the boat's radio first with `--remote`, then the ground one.
- **`SERIAL_SPEED`** is in thousands (57 is 57600) and must match whatever the radio is plugged into: `SERIAL1_BAUD` on the Pixhawk, 57600 in our tools.
- **Saved files** are `NAME,VALUE`, like our other settings. A file may hold only some settings; the rest are left alone. Encryption keys are not saved or set.
- Some settings become available only after another is stored, such as those that depend on `RATE/FREQBAND`. Set that one first, then load the rest.

**Which manual:** use RFDesign's *RFD900x Peer-to-peer V3.X User Manual* V1.5. The *RFD900 Radio Modem Data Sheet* (2013) is for the older radio, and its register numbers differ: S15 is the node ID there but encryption on ours. The tool goes by name, and uses that datasheet's limits only for old radios that cannot report their own.

Reading and saving were tested Dec 28 on our ground radio (RFD900x2-US, SiK 3.57). Writing and `--remote` have only been tested against a pretend radio.

## QGroundControl

QGroundControl (stable 5.1) supports Ubuntu 26.04. Do bench steps 1 and 2 first.

1. Install its libraries. Its guide says `libfuse2`; on this Ubuntu the package is `libfuse2t64`.

   ```bash
   sudo apt install -y libfuse2t64 libxcb-xinerama0 libxkbcommon-x11-0 libxcb-cursor0
   ```

2. Download the Linux x86_64 AppImage from the [stable install page](https://docs.qgroundcontrol.com/Stable_V5.1/en/qgc-user-guide/getting_started/download_and_install.html), make it executable, and open it.
3. Flash with the battery disconnected and the Pixhawk plugged directly into the computer, not a hub: Vehicle Setup > Firmware > ArduPilot > Rover > Stable. If Stable is no longer 4.7.3, choose Local file and use the one from `./mb setup firmware`.
4. Load our settings (bench step 4), then reopen QGroundControl.
5. In Vehicle Setup, calibrate the accelerometer, compass and radio, and check the flight modes: Manual, Loiter, Auto. Radio calibration records the throttle stick's bottom as stop, so afterwards set `RC3_TRIM` to 1500: stop is the middle of the stick.
6. In Plan, draw an inclusion polygon on the Fence tab, add the mark as a waypoint, and upload.
7. For telemetry, plug in the RFD900x ground modem. If it does not connect by itself, add a serial link at 57600 baud.

## Tuning on the water

None of this can be done on the bench. Go in this order, saving a log and the settings after each step:

1. **Manual:** drives straight, turns correctly, stops.
2. **Cruise:** drive steadily at 50-80% throttle, note the speed, and set `CRUISE_THROTTLE` and `CRUISE_SPEED` to match.
3. **Speed control, in Acro:** `ATC_SPEED_P` first, then `ATC_SPEED_I`.
4. **Turn rate, in Acro:** `ATC_STR_RAT_FF` first, then P and I at about 20% of it. ArduPilot calls this the most important one for steering.
5. **Station-keeping:** `LOIT_RADIUS` and `LOIT_TYPE`. Smaller radius means a tighter hold but more motor work.

Acro is not on our handset switch; select it from QGroundControl. ArduPilot also has a Rover QuickTune script that can automate steps 3 and 4.
