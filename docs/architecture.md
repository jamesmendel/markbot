# Architecture

## System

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

## Power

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

Estimates, not measurements:

| Mode | Draw |
|---|---|
| Hotel load (FC, GPS, radios) | ~6 W |
| Station-keeping | ~25 W |
| Transit | ~250 W |
| Full throttle current | ~34 A |
| Daily energy estimate | ~310 Wh/day (640 Wh pack) |

The XT90 is the battery disconnect; a separate switch is optional.

## Control

A Pixhawk 6C running ArduPilot Rover does navigation, station-keeping and failsafes. Exact settings are in [configuration](configuration.md).

```mermaid
stateDiagram-v2
    [*] --> Disarmed
    Disarmed --> Armed: ELRS arm
    Armed --> Transit: mission or new position<br/>~1 m/s cap
    Transit --> Loiter: at position
    Loiter --> Transit: new position (telemetry)
    Transit --> Loiter: low battery or fence breach
    Transit --> ReturnHome: handset or ground station lost
    Loiter --> ReturnHome: handset or ground station lost
    Transit --> Hold: critical battery or position lost
    Loiter --> Hold: critical battery or position lost
    Loiter --> FoulingResponse: position error + high current
    FoulingResponse --> Loiter: cleared
    Transit --> EStop: RC e-stop
    Loiter --> EStop: RC e-stop
    Hold --> EStop: RC e-stop
    EStop --> Disarmed: disarm
```

### Loiter and Hold are different

This matters for safety on the water:

- **Loiter** keeps station. The bot drifts freely inside a set radius (2 m by default) and drives back when it leaves it.
- **Hold** stops the motors. On water the bot **drifts** with wind and current until someone recovers it.

The handoff chose Hold for low battery and fence breach. On Dec 21 this changed: fence breach, low battery and lost handset signal now **keep station**. Only a critical battery, or losing its position, stops the motors. The cost is that the props may be turning when someone recovers the bot, so use the emergency stop first.

### Emergency stop

A handset switch stops the motors. It does not disarm the bot; disarming is a separate step.

### Fouling response is custom software

The plan is to notice sustained position error with high current, pulse the thrusters in reverse, and alert shore if that does not clear it. ArduPilot has no such feature built in. It will need a script running on the Pixhawk, which nobody has written yet. Intake guards are the only fouling protection until then.

### Layers of protection

1. A person supervising with the handset.
2. GPS fence around the race area, 10 m margin.
3. Transit speed cap of ~1 m/s in autonomous modes. Manual driving is **not** covered by that cap.
4. Intake guards on both thrusters.
5. LiDAR auto-stop, deferred until after the first water test.
