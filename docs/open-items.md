# Open Items

## Decisions needed

- [ ] **Battery thresholds:** settings use 30% low and 15% critical, as estimates. Confirm once real current draw is known.
- [ ] **Hold quality:** what radius, for how long, in what wind and current, counts as success?
- [ ] **Handset layout:** provisionally channel 5 arms, 6 changes mode, 7 is emergency stop. Confirm on the handset.

## Software

- [ ] Download the Pixhawk firmware (`./mb setup firmware`, not yet tried).
- [x] Replace estimated hull and thrust numbers from a water test (Dec 26, pool). Wind and current response still estimated.
- [ ] Try `no-steer-i` on the boat, then `./mb validate` that log ([findings](software.md#findings-dec-26-simulated-not-yet-tried-on-the-boat)).
- [ ] **A mark sent by radio can lose the boat in a current** (simulated). Until `hold-tight` is proven on the water, switch to Loiter once it arrives. Then set `WP_RADIUS` to 1.
- [ ] Write the fouling script after the first water test.

## Before or during the build

- [ ] Dec 22 stock check. Confirm all Dec 17 orders arrived (glands, XT90/XT60, wire, fuses, HDPE, flange, flag, hardware, rings, studs, grease, straps), plus fenders due Dec 21.
- [ ] Confirm arrivals never recorded: Pixhawk/PM02/GPS bundle, Pelican cases, RP1, RadioMaster Pocket, RFD900x.
- [ ] Measure the new 10 AWG jacket. It must be 3.7–4.3 mm to seal in the power WetLinks (earlier wire: 4.11 mm).
- [ ] LiFePO4 charger (≤14.6 V, 20 A recommended). Bill is buying this himself.
- [ ] 3D-print the T200 guards, with M3×10 bolts, before the first water test.
- [ ] Set final mast height and trim after the float test (target ~4–5 ft above deck).
- [ ] Confirm what the XT60 connectors are for; no wiring uses them.

## Missing files

The handoff refers to these, but they are not on this machine:

- [ ] `markbot-wiring-schematic` and `markbot-wiring-detail` (.png/.pdf), the authoritative wiring drawings
- [ ] `markbot-construction-drawing` (.png/.pdf)
- [ ] `markbot-bom-schematic-wiring.pdf`, the helper package
- [ ] `markbot-test-plan.md`, the full water test plan
- [ ] `markbot-v1-proposal` (.md/.pdf), Rev 6
- [ ] `mark-bot-expense-ledger.csv`

## Risks

- **Kelp fouling at MBYC.** Guards, reverse bursts and detection are unproven until the water test, and the last two are not written.
- **Compass interference** from the battery and ESC wiring. GPS/compass goes high on the mast; calibrate and check `COMPASS_ORIENT`.
- **Fender durability and attachment in chop.** Accepted for the prototype; PVC hulls for the fleet.
- **WetLink sealing on the new wire.** Measure, grease, leak-check.

## After the prototype

Software and multi-bot ideas are in the [backlog](backlog.md).

- **Automated anchor** (discussed Dec 15): 6–8 ft depth, ≤2:1 scope, 12–16 ft rode; hybrid anchor plus thruster trim; DIY sealed winch ~$250–450. Spec offer open.
- **RTK GPS** (~$409 net), V2.
- **Wind survey** (~$665), V2.
- **LiDAR auto-stop** (~$120), after the first water test.
- **Fleet version:** PVC hulls; final manual, material list and expense accounting to the MBYC race committee.
