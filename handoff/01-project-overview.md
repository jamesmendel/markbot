# 01 — Project Overview

## Purpose
Replace anchored race marks with a self-propelled buoy that drives to a GPS position and holds station, for M15 club racing at MBYC. One prototype first: prove station-keeping, then decide on a fleet.

**First proof-of-concept test:** bot drives to a position Bill specifies and holds there. Mission (waypoint + Loiter) can be loaded over USB beforehand; ELRS handset arms, switches modes, and is the emergency stop. RFD900x telemetry (live map position, remote repositioning, fouling alert to shore) was added anyway (Option B, Dec 6) so live telemetry is available from the first water test. Hold quality is verified after the fact from the Pixhawk onboard GPS log.

## Platform (current design, Dec 17 revision)
- Twin-pontoon catamaran: two inflatable boat fenders (Five Oceans 8.5"×27") as pontoons — chosen over hand-built PVC hulls for cost/safety on the prototype; PVC hulls deferred to fleet version.
- HDPE deck 36" wide × 24" long, cut from one 1/2"×24"×36" sheet; fender centers 32"; overall beam ~40".
- Nothing bolts to the fenders: strapped through eyes and over the top (2" webbing, stainless buckles).
- Battery forward (Pelican 1550, Box B), electronics aft (Pelican 1200, Box A), thrusters at stern ~4" below waterline, mast aft on centerline.
- Mast: ~5 ft of 3/4" PVC (on hand) in a slip floor flange, cross-bolted, removable; orange flag ~12"×18"; GPS at top, antennas vertical below GPS; trim to ~4–5 ft above deck after testing.

## Propulsion / control
- 2× Blue Robotics T200 thrusters, counter-rotating (one CW prop, one CCW), Basic ESCs (R3, no BEC), differential drive.
- Pixhawk 6C + PM02 V3 power module, ArduPilot Rover: Output 1 = ThrottleLeft, Output 3 = ThrottleRight, 1500 µs stop.
- M9N GPS V2 (IST8310 compass) on GPS1. No buzzer/safety switch: `BRD_SAFETYENABLE=0`. Compass orientation fallback `COMPASS_ORIENT=6`.
- RFD900x 915 MHz telemetry on TELEM1; RadioMaster Pocket ELRS + RP1 V2 receiver on TELEM2/CRSF (`SERIAL2_PROTOCOL=23`, `RSSI_TYPE=3`, `RC_OPTIONS +8192`).

## Safety design
- GPS polygon fence: `FENCE_ENABLE=1, TYPE=6, MARGIN=10m, ACTION=2, OPTIONS=4`.
- RC supervision + ~1 m/s transit cap; e-stop via `RCx_OPTION=31`.
- Low battery: Hold + alert, **not** RTL.
- Kelp/fouling: T200 intake guards (3D-printed, M3×10) + reverse bursts + fouling detection (position error + current draw). No unprotected propeller (M200 open prop rejected).
- Collision: fence + RC supervision + speed cap. LiDAR auto-stop deferred (~$120) until after first water test.
- Verified parameters: `AVOID_BEHAVE=1`, `PRX1_TYPE=5`.

## Budget
Prototype ~$2,334 (parts $2,112.24 + ~$222 hardware estimates), before shipping/tax. Ledger: `../mark-bot-expense-ledger.csv`. At completion: final manual + material list + full expense accounting, recipient MBYC race committee (to confirm).

## Key decisions log
- Dec 4: project set up; proof-of-concept needs no radio, but Dec 6 Bill chose Option B — order everything including RFD900x now.
- Dec 6: ordering underway; Bill pays each checkout himself. Power WetLinks held until 10 AWG wire measured (4.11 mm OD — fits M10-4.5mm-HC seal range 3.7–4.3 mm; recheck new wire jacket OD).
- Dec 15: automated anchor is a post-prototype add-on, not in Dec 23 build.
- Dec 17: flotation back to boat fenders (cost/safety); cheap fuse setup (MIDI main + inline ATC branches + distribution studs, no Blue Sea 5025); everything remaining ordered; stock check Dec 22.
- Charger: LiFePO4, ≤14.6 V, 20 A recommended — Bill buying himself, do not order/nudge.
