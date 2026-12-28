# Software Preparation Design

**Why:** arrive at the first hardware test with settings already exercised, so bench time goes to hardware problems.

**Goals:** a simulated boat that drifts; one settings file shared by simulator and Pixhawk; repeatable failure tests; a log report that works on simulated and real logs; hardware tools ready.

**Not included:** kelp/fouling script (after the first water test), LiDAR, fleet features. The simulator does not prove real thrust, chop, or compass behavior.

## Approved behavior (James, Dec 21)

Keep station on fence breach, low battery and lost handset signal. Stop the motors when the battery becomes critical. Telemetry loss is ignored (proposed default).

## Approaches

- **ArduPilot's built-in boat model:** least work, but it has no wind, current or drift, so a boat with dead motors appears to hold station. Rejected.
- **ArduPilot plus our own small physics model (chosen):** ArduPilot supports this over UDP. About 150 lines, adds current, wind and drag.
- **Full marine simulator (Gazebo):** realistic waves, but heavy setup and still untuned to our hull. Not worth it yet.

## Constraints

ArduPilot Rover 4.7.3; Ubuntu 26.04 without pip, compiler or make; everything stays inside the project folder. Hull and battery numbers in the model and settings are estimates until measured.
