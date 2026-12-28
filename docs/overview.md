# Overview

## Purpose

Replace anchored race marks with a buoy that drives to a GPS position and holds station. One prototype first: prove station-keeping, then decide on a fleet.

## First proof of concept

The bot drives to a position Bill specifies and holds there.

- The mission can be loaded over USB beforehand.
- The ELRS handset arms the bot, switches modes, and is the emergency stop.
- RFD900x telemetry gives live map position, remote repositioning and fouling alerts from the first water test. It is not strictly needed for the proof of concept.
- Hold quality is judged afterward from the Pixhawk's onboard GPS log. No pass/fail hold radius has been set yet ([open items](open-items.md)).

## Physical design

- **Hull:** twin-pontoon catamaran. The pontoons are two inflatable boat fenders (Five Oceans 8.5"×27") at 32" centers; overall beam ~40".
- **Deck:** HDPE, 36" wide × 24" long, from one 1/2"×24"×36" sheet.
- **Attachment:** nothing bolts to the fenders. They are strapped through the eyes and over the top with 2" webbing and stainless buckles.
- **Layout:** battery forward (Box B, Pelican 1550), electronics aft (Box A, Pelican 1200), thrusters at the stern ~4" below the waterline, mast aft on the centerline.
- **Mast:** ~5 ft of 3/4" PVC in a slip floor flange, cross-bolted and removable. GPS at the top, antennas vertical below it, orange flag ~12"×18". Trim to ~4–5 ft above deck after testing.
- **Propulsion:** two Blue Robotics T200 thrusters with counter-rotating props, steered by differential thrust.

## Budget

~$2,334 before shipping and tax: $2,112.24 in parts plus ~$222 estimated hardware. The finished project also owes a final manual, material list and full expense accounting, probably to the MBYC race committee (to confirm).

## Decisions

| Date (2026) | Decision | Why |
|---|---|---|
| Dec 4 | Proof of concept does not need a telemetry radio | Mission can be loaded over USB |
| Dec 6 | Order everything now, including RFD900x ("Option B") | Live telemetry from the first water test |
| Dec 6 | Bill pays each checkout himself | |
| Dec 15 | Automated anchor comes after the prototype | Not part of the Dec 23 build |
| Dec 17 | Boat fenders instead of PVC hulls | Cost and safety; PVC hulls move to the fleet version |
| Dec 17 | MIDI main fuse, inline ATC branch fuses and distribution studs instead of a Blue Sea 5025 | Cost |
| — | Low battery does not trigger return-to-launch | Bot should not transit unattended |
| — | No unprotected propeller (M200 open prop rejected) | Safety and kelp |
| — | LiDAR auto-stop deferred until after the first water test | Fence, RC supervision and speed cap cover the prototype |
| — | Bill is buying the charger himself; do not order or nudge | LiFePO4, ≤14.6 V, 20 A recommended |
| Dec 21 | Keep station on fence breach, low battery or lost handset; stop at critical battery | A stopped bot drifts away |

The handoff did not record a reason for the low-battery decision; the one above is our reading.
