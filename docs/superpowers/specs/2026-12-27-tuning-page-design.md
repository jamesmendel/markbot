# Tuning page for the real boat

Approved by James, Dec 27, 2026.

**Why:** tune Loiter on the water without QGroundControl: change settings during a hold, see the boat against its mark, and keep a record of which settings gave which result.

**What it does**

- `./mb tune` connects over the ground radio (or USB) and opens a page on this computer.
- Shows the boat, its trail and the mark Loiter is really holding, and how old the data is.
- Sends Loiter tuning settings, alone or from `experiments/*.param`. Each is read back from the boat.
- **Sends only while the boat is disarmed or holding in Loiter.** "Back to previous" works in any mode, so it still works after switching to Manual.
- Starts a new result row for each hold and each change. Records the session.

**What it never does:** arm, disarm, drive, change mode, move the mark. The handset does those.

**Approaches**

| | Trade-off |
|---|---|
| **Own page, same server and settings files as the simulator (chosen)** | Small, made for this job. QGroundControl must be closed |
| QGroundControl plus a script | Nothing new to look at, but no record of settings against results |
| MAVProxy sharing the radio with both | Both open at once, but another program to run, and twice the radio traffic |

**Limits:** distance is the boat's own GPS estimate. Settings persist on the boat after a restart.
