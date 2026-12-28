# Backlog

Ideas for after the prototype. **Nothing here is approved or being built.** Other hardware ideas (anchor, RTK, wind sensor, LiDAR, PVC hulls) are in [open items](open-items.md#after-the-prototype).

## Race controller app

A simple app for setting race marks, used instead of QGroundControl on race day. QGroundControl stays for calibration and troubleshooting.

**User:** most likely someone on the race committee boat (James, Dec 21).

**What was asked for**

- Map focused on the club's own water.
- Fence set up once.
- Templates for common courses, such as "I".
- Suggested mark positions from the wind reading, adjustable by hand.
- Several bots controlled from one host.

**Proposed design**

- Web app on a small computer aboard, opened on a tablet over local Wi-Fi. No internet needed.
- Daily steps: choose a course, check the wind, adjust, send. Nothing moves until Send is pressed.
- The app checks that each bot already holds the right fence; the Pixhawk stores it.
- Wind is typed in at first. A sensor later, averaged over several minutes so marks do not chase every shift.
- A GPS on the committee boat could place the start line.
- Bots drive in straight lines, so the app must check routes against shore, other bots and racing boats.

**Suggested order**

1. One bot: map, status, drag to move.
2. Course templates with typed-in wind.
3. Several bots, in simulation first.
4. Live wind.

Stages 1-3 can be developed in the simulator. Do not rely on them on the water until the first water test shows how well a bot holds and how fast it moves.

## Radio for several bots

Holding position is autonomous, so the radio only carries new targets, stop commands and status.

| Option | For | Against |
|---|---|---|
| One link, switched between bots | Standard firmware | No status from the other bots; settings change on every switch |
| Shared network (**preferred**) | Status from every bot | Needs different firmware on the RFD900x |

Preferred use: move one bot at a time, listen to all.

Found so far, mostly from forums and a third-party copy of the manual, **not tested**:

- RFDesign has multipoint firmware for the RFD900x. It is not loaded by default.
- Every radio shares one network ID and has its own node ID. Sources disagree on which node ID the ground radio uses.
- Radios with different firmware types reportedly conflict, so all must be changed together.
- One user with four drones reported dropped data.
- Each Pixhawk also needs its own MAVLink system ID.

Next step: check RFDesign's official manual, then test with two bots before buying radios for a fleet.

Sources: [multipoint manual (third-party copy)](https://manuals.plus/rfdesign/rfd900x-multipoint-firmware-manual), [four-drone report](https://discuss.ardupilot.org/t/multi-drone-communication-setup-using-rfd900x-radios-unlocked/143209), [multi-radio tests](https://discuss.ardupilot.org/t/rfd900x-configuration-and-tests-with-multiple-radios/55382)

## Emergency stop for several bots

It must not depend on the app or its telemetry link.

| Option | For | Against |
|---|---|---|
| Handset selects one bot | Other marks stay put | Slow in an emergency. Unselected bots see a lost handset: they hold where they are, and one on its way to a mark stops short |
| One switch stops every bot (**leaning this way**) | Fast and simple | All marks drift until restarted. Arm and mode switches also reach every bot |

Not tested: whether several ELRS receivers work reliably with one handset at the same time.

Sources: [ExpressLRS Model Match](https://www.expresslrs.org/software/model-config-match/), [ExpressLRS team racing](https://expresslrs.org/software/teamracing)

## Questions to settle

- [ ] Is it acceptable for the emergency stop to stop every bot at once?
- [ ] What exactly is the "I" course? Assumed to be straight upwind/downwind.
- [ ] Which other courses need templates, with what leg lengths?
- [ ] How many bots?

## What to learn from the prototype

- Radio range and reliability from a committee boat.
- How long a bot takes to reach a new mark.
- Hold distance in real wind and current.
