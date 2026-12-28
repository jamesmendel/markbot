# Build and Test

The construction drawing, `markbot-construction-drawing.png`, was not included in the handoff. It shows: deck 36"W×24"L from one 24×36 HDPE sheet, fender centers 32", beam ~40", battery forward, electronics aft, thrusters stern ~4" below waterline, mast aft centerline.

## Assembly sequence (proposed, Dec 23 build)
1. **Stock check Dec 22** against the [bill of materials](bill-of-materials.md) — flag gaps before build day.
2. Cut/drill HDPE deck; mount Box A (aft) and Box B (forward), mast flange aft centerline.
3. Strap fenders under deck (centers 32"), inflate firm; verify nothing bolts to fenders.
4. Mount T200s on brackets at stern, ~4" below waterline, counter-rotating props; fit 3D-printed guards (M3×10).
5. Wire power per [wiring](wiring.md): battery → 50A MIDI → XT90 → WetLinks → PM02 → studs → 20A ATC branches → ESCs. Verify 10 AWG jacket OD in WetLink seal range (3.7–4.3 mm) before sealing; silicone grease on seals.
6. Wire signals: PM02→POWER1, Output 1/3 signal+GND only, GPS1, TELEM1 RFD900x, TELEM2 RP1 crossed.
7. Mast: 3/4" PVC in slip flange, cross-bolt, GPS top, antennas vertical below GPS, orange flag.
8. Bench config: ArduPilot Rover differential, fence, e-stop, low-battery Loiter+alert, CRSF; see [configuration](configuration.md).

## Bench / dock checks
- Thrusters bucket-test only — **never run dry more than a few seconds**; confirm counter-rotation and differential direction (left/right not swapped).
- Compass calibration away from metal; GPS lock on mast.
- ELRS bind, arm/disarm, mode switches, e-stop function.
- Telemetry link to ground station; live position on map.
- Leak check boxes/WetLinks/glands before water.

## Water test (summary)

The full plan, `markbot-test-plan.md`, was not included in the handoff.

1. Tethered/near-dock float test: trim, mast height, thruster submergence.
2. Manual RC drive: differential steering, transit speed cap ~1 m/s.
3. Proof-of-concept: load waypoint + Loiter, arm via ELRS, bot drives to position and holds; verify from onboard GPS log (plot track, hold radius).
4. Telemetry repositioning; fence breach behavior; e-stop from shore.
5. Endurance: station-keeping current draw vs ~25 W estimate; fouling/reverse-burst behavior if kelp present (needs the fouling script, not yet written).

## Operating rules (draft)
- RC supervision at all times; e-stop ready.
- Polygon fence set for the race area before arming; 10 m margin.
- Low battery = keep station + alert, recover manually (no RTL). At critical battery the motors stop and the bot drifts.
- Wait for a position fix before selecting Loiter or Auto, and confirm the mode changed. If refused, move the switch away and back.
- Use the emergency stop before approaching the bot; it may be holding station with props turning.
- Recover bot if fouling alert persists after reverse bursts.
