# Calibrated Simulator Design

**Why:** tune and confirm the boat's dynamics and controls, above all Loiter, without a pool trip for every idea. Approved by James, Dec 26.

**Goals, in order**
1. Boat physics fitted to the real pool log (`logs/log0015.BIN`), with the error on data not used for fitting reported.
2. Simulated Loiter, with the real firmware and settings, that shows the same hold radius, swing period, turn rates and motor activity as the real holds.
3. Fast comparison of Loiter settings, stating which conditions are measured and which are guesses.
4. A live browser view (`./mb sim`): drive, change mode, move the mark, emergency stop, change wind and current, change tuning settings. Replay of the real log beside the simulated boat.

**Not included:** kelp, detailed waves, several boats, Gazebo.
**Failure would be:** a good-looking simulator whose Loiter ranking does not carry over to the boat.

## Approaches
- **Upgrade the existing ArduPilot + Python physics (chosen):** same firmware and settings files as the boat; only the hull model was guesswork.
- **Gazebo:** heavy setup, and needs the same calibration.
- **Browser-only physics:** easy to share, but does not run the real firmware, so tuning would not transfer.

## Constraints and known limits
- Stays in this folder; no new Python packages. Existing tests and `./mb experiment` keep working and use the new physics.
- The log is a small, sheltered pool: top speed about 0.8 m/s. Wind, current, chop and full throttle are extrapolation.
- The video was filmed about 39 minutes before the log starts, so it is used for appearance only. It shows one yellow case and no mast or flag; the view offers "as filmed" and "full build".
