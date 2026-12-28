# 02 — System Architecture

## System block diagram

```mermaid
flowchart TB
    subgraph Shore
        TX[RadioMaster Pocket ELRS<br/>handset: arm / modes / e-stop]
        GCS[Ground station laptop<br/>Mission Planner / QGC]
        RFDG[RFD900x ground modem]
        GCS --- RFDG
    end
    subgraph Bot
        subgraph BoxA[Box A - Pelican 1200 electronics]
            FC[Pixhawk 6C<br/>ArduPilot Rover]
            PM[PM02 V3 power module]
            ESC_L[Basic ESC - left]
            ESC_R[Basic ESC - right]
            RFDA[RFD900x air modem]
            RP1[RP1 V2 ELRS receiver]
            STUDS[+/- distribution studs]
        end
        subgraph BoxB[Box B - Pelican 1550 battery]
            BATT[LiTime 12V 50Ah LiFePO4<br/>640 Wh]
            FUSE[50A MIDI main fuse]
            XT[XT90 disconnect]
            BATT --> FUSE --> XT
        end
        GPS[M9N GPS + IST8310 compass<br/>mast top]
        T_L[T200 thruster CW]
        T_R[T200 thruster CCW]
        XT -->|10 AWG via WetLinks| PM
        PM --> STUDS
        STUDS -->|12 AWG + 20A ATC| ESC_L
        STUDS -->|12 AWG + 20A ATC| ESC_R
        PM -->|6-pin POWER1| FC
        FC -->|Output 1 signal/GND| ESC_L
        FC -->|Output 3 signal/GND| ESC_R
        ESC_L --> T_L
        ESC_R --> T_R
        GPS -->|GPS1 keyed| FC
        RFDA -->|TELEM1| FC
        RP1 -->|TELEM2 CRSF crossed| FC
    end
    TX -. ELRS .-> RP1
    RFDG -. 915 MHz telemetry .-> RFDA
```

## Power architecture

```mermaid
flowchart LR
    B[Battery + M8 lug] --> F[50A MIDI fuse<br/>M5 studs]
    F --> X[XT90]
    X --> W[4x WetLink M10-4.5mm-HC<br/>10 AWG, seal 3.7-4.3mm]
    W --> PM[PM02 IN]
    PM -->|OUT| S[+/- studs Box A]
    S -->|12 AWG red, 20A ATC| EL[ESC-L +]
    S -->|12 AWG red, 20A ATC| ER[ESC-R +]
    S -->|12 AWG black| ELN[ESC-L -]
    S -->|12 AWG black| ERN[ESC-R -]
    PM -->|6-pin| FC[Pixhawk POWER1]
```

### Power budget (estimates)
| Mode | Draw |
|---|---|
| Hotel load (FC, GPS, radios) | ~6 W |
| Station-keeping | ~25 W |
| Transit | ~250 W |
| Full throttle current | ~34 A |
| Daily energy estimate | ~310 Wh/day (640 Wh pack) |

## Control / safety logic

```mermaid
stateDiagram-v2
    [*] --> Disarmed
    Disarmed --> Armed: ELRS arm
    Armed --> Transit: mission waypoint<br/>~1 m/s cap
    Transit --> Loiter: at position<br/>GPS station-keeping
    Loiter --> Transit: new position (telemetry)
    Loiter --> HoldAlert: low battery<br/>(Hold + alert, not RTL)
    Transit --> HoldAlert: low battery
    Loiter --> FoulingResponse: position error + high current<br/>reverse bursts
    FoulingResponse --> Loiter: cleared
    Armed --> EStop: RC e-stop RCx_OPTION=31
    Transit --> EStop: RC e-stop / fence breach
    Loiter --> EStop: RC e-stop
    EStop --> Disarmed: disarm
```

- Fence: `FENCE_ENABLE=1, FENCE_TYPE=6 (polygon), FENCE_MARGIN=10, FENCE_ACTION=2, FENCE_OPTIONS=4`
- Differential drive: Output 1 ThrottleLeft, Output 3 ThrottleRight, 1500 µs = stop, counter-rotating props cancel torque.
- Fouling detection: sustained position error + elevated current → reverse burst sequence → alert to shore via telemetry.
