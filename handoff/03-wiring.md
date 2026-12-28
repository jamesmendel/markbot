# 03 — Proposed Wiring

Authoritative drawings: `../markbot-wiring-schematic.png` (schematic) and `../markbot-wiring-detail.png` (pin-to-pin). This file is the text/Mermaid equivalent for handoff.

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
| M9N GPS | Pixhawk GPS1 | Keyed JST-GH 10-pin | No buzzer/safety switch; `BRD_SAFETYENABLE=0` |
| RFD900x air | Pixhawk TELEM1 | Serial | 915 MHz telemetry |
| RP1 V2 | Pixhawk TELEM2 | TX/RX crossed + power/GND | CRSF: `SERIAL2_PROTOCOL=23`, `RSSI_TYPE=3`, `RC_OPTIONS +8192` |
| Battery + | 50A MIDI → XT90 → WetLinks | 10 AWG red | M8 lug battery, #10 MIDI |
| Battery − | XT90 → WetLinks | 10 AWG black | |
| PM02 OUT +/− | Distribution studs | — | 1/4" ring lugs |
| + stud | Each ESC + | 12 AWG red via 20A ATC | One fuse per ESC branch |
| − stud | Each ESC − | 12 AWG black | |

## Cable entries
- IP68 nylon cable glands M12/M16 (6 ordered) for non-WetLink penetrations.
- Thruster cables through M10-6.5mm-LC WetLinks; inter-box power through M10-4.5mm-HC WetLinks.
