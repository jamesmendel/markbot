# Wiring

The authoritative drawings are `markbot-wiring-schematic.png` (schematic) and `markbot-wiring-detail.png` (pin to pin). They were **not included** in the handoff; get them before build day. This page is the text equivalent.

## Power wiring

```mermaid
flowchart TB
    BP[Battery + terminal<br/>M8 ring lug] --> MIDI[50A MIDI fuse<br/>#10 ring lugs on M5 studs]
    MIDI --> XT90P[XT90 +]
    BN[Battery - terminal<br/>M8 ring lug] --> XT90N[XT90 -]
    XT90P -->|10 AWG red<br/>WetLink HC| PMIN_P[PM02 IN +]
    XT90N -->|10 AWG black<br/>WetLink HC| PMIN_N[PM02 IN -]
    PMIN_P --> PMOUT_P[PM02 OUT +]
    PMIN_N --> PMOUT_N[PM02 OUT -]
    PMOUT_P --> STUDP[+ distribution stud<br/>1/4 in ring lugs]
    PMOUT_N --> STUDN[- distribution stud<br/>1/4 in ring lugs]
    STUDP -->|12 AWG red via 20A ATC inline| ESCL_P[ESC-L power +]
    STUDP -->|12 AWG red via 20A ATC inline| ESCR_P[ESC-R power +]
    STUDN -->|12 AWG black| ESCL_N[ESC-L power -]
    STUDN -->|12 AWG black| ESCR_N[ESC-R power -]
    ESCL_P --> TL[T200 left<br/>WetLink M10-6.5mm-LC]
    ESCR_P --> TR[T200 right<br/>WetLink M10-6.5mm-LC]
```

Notes:
- Cheap fuse setup (Dec 17): Littelfuse MIDI holder (04980903ZXT no-fuse, or 04980900ZXT ships 150A — swap to 50A) + 2× inline 20A ATC branch fuses + insulated distribution studs. No Blue Sea 5025. Switch optional — XT90 is the disconnect.
- Ring terminals, not spade: 5/16" battery, #10 MIDI, 1/4" studs. Heat-shrink rings + butt connectors.
- 6 WetLinks total: 4× power M10-4.5mm-HC (seal 3.7–4.3 mm — **verify new 10 AWG jacket OD before assembly**; earlier wire measured 4.11 mm), 2× thruster M10-6.5mm-LC (6.4 mm cable OD).
- Silicone grease on WetLink seals. **No threadlocker on polycarbonate thrusters.**

## Signal wiring (pin-to-pin)

```mermaid
flowchart LR
    subgraph Pixhawk6C
        PWR[POWER1 6-pin]
        OUT1[Output 1]
        OUT3[Output 3]
        GPS1[GPS1 keyed]
        T1[TELEM1]
        T2[TELEM2]
    end
    PM02[PM02 V3] -->|6-pin cable| PWR
    OUT1 -->|signal white + GND black<br/>center + NOT connected| ESCL[ESC-L servo lead]
    OUT3 -->|signal white + GND black<br/>center + NOT connected| ESCR[ESC-R servo lead]
    GPS[M9N GPS V2<br/>IST8310, JST-GH 10-pin] --> GPS1
    RFD[RFD900x air] -->|TELEM1| T1
    RP1[RP1 V2 ELRS] -->|TX/RX crossed, CRSF| T2
```

| From | To | Wires | Notes |
|---|---|---|---|
| PM02 | Pixhawk POWER1 | 6-pin cable | Power + current/voltage sense |
| Pixhawk Output 1 | ESC-L | Signal (white), GND (black) | Center (+) pin unconnected — Basic ESC has no BEC |
| Pixhawk Output 3 | ESC-R | Signal (white), GND (black) | Center (+) pin unconnected |
| M9N GPS | Pixhawk GPS1 | Keyed JST-GH 10-pin | No buzzer/safety switch, so set `BRD_SAFETY_DEFLT=0` ([why](configuration.md#corrections-to-the-handoff)) |
| RFD900x air | Pixhawk TELEM1 | Serial | 915 MHz telemetry |
| RP1 V2 | Pixhawk TELEM2 | TX/RX crossed + power/GND | CRSF; settings in [configuration](configuration.md) |
| Battery + | 50A MIDI → XT90 → WetLinks | 10 AWG red | M8 lug battery, #10 MIDI |
| Battery − | XT90 → WetLinks | 10 AWG black | |
| PM02 OUT +/− | Distribution studs | — | 1/4" ring lugs |
| + stud | Each ESC + | 12 AWG red via 20A ATC | One fuse per ESC branch |
| − stud | Each ESC − | 12 AWG black | |

## Cable entries
- IP68 nylon cable glands M12/M16 (6 ordered) for non-WetLink penetrations.
- Thruster cables through M10-6.5mm-LC WetLinks; inter-box power through M10-4.5mm-HC WetLinks.

## RFD900x air modem to TELEM1

From the [RFD900x datasheet V1.2](https://files.rfdesign.com.au/Files/documents/RFD900x%20DataSheet%20V1.2.pdf), section 4. Odd pins are one row, even pins the other; pin 1 has the square pad. Pins 1, 2 and 16 are ground.

| TELEM1 pin | RFD900x pin |
|---|---|
| 1 (5 V) | 4 (Vcc), not 5 or 6 |
| 2 (TX) | 7 (RX) |
| 3 (RX) | 9 (TX) |
| 6 (GND) | 2 (GND) |

Flow control (TELEM1 4 and 5) is left unconnected. The modem can draw 1 A at full power: check the supply before raising transmit power.

## Compass mounting

- **GPS module:** flat, top up, **LED side toward the bow**, with its orientation setting at 6 (Yaw270). Measured Dec 26 by reading the compass with the LED facing north, then south. This board keeps the GPS compass in slot 3, so the setting is `COMPASS_ORIENT3`; check `COMPASS_DEV_ID3` is 658953 before editing it.
- **Pixhawk:** arrow to port, `AHRS_ORIENTATION` 6.
- After any compass calibration, check the heading at north, east, south and west.

**Dec 26, compass offsets fitted from a loiter log** (boat turned through full circles, level; not a QGroundControl calibration). Old → new: GPS compass `COMPASS_OFS3_X` -35.7 → 2.3, `OFS3_Y` 112.1 → 38.1; internal `COMPASS_OFS2_X` -42.2 → 18.8, `OFS2_Y` 27.9 → -14.1. Previous board state: `config/backups/board-2026-12-26-140734.param`. Recalibrating replaces these.
