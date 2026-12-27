# Operation Procedure - Track Pacer Drone (quick checklist)

A one-page version of the Operation Manual. If anything here is unclear,
open **Operation_Manual.pdf** - the same steps are explained with pictures.

> **First time on this project?** Do the three "get the code" commands in
> **Step 0 of the README**, then the one-time install in
> **Installation_Manual.pdf** (7 steps). After that, this checklist is all
> you need for every flight.

---

## Before every session (one-time setup was done in installation)

1. Computer is on, Ubuntu desktop is running, internet is not needed.
2. You know your three windows: **1 = the world**, **2 = the translator**,
   **3 = the coach**.

## Start

**Easy way (recommended):**

1. Open a terminal (Ctrl+Alt+T).
2. Type:
   ```bash
   cd ~/track_pacer_ws
   ./scripts/run_all.sh
   ```
3. Wait about 1 minute. The Gazebo window opens, the drone takes off by itself.

**Watch for these lines in order (they mean all is well):**

- `[INFO] track_pacer ready: lap 400.00 m | target lap 60.00 s (6.67 m/s)`
- `[INFO] armed (confirmed via vehicle_status)`
- `[INFO] reached start line - pacing 6.67 m/s along the oval`
- `[INFO] lap 1 complete`

## During the flight (all optional, each in any free terminal)

- Watch finished laps:
  `ros2 topic echo /pacer_node/lap_times`
- Watch path accuracy (prints only while pacing):
  `ros2 topic echo /pacer_node/cross_track_error`
- Fly a 59-second lap instead of 60:
  `ros2 param set /pacer_node/target_lap_time 59.0`
- Fly at 8 metres instead of 5:
  `ros2 param set /pacer_node/altitude 8.0`
- Check a current setting:
  `ros2 param get /pacer_node/target_lap_time`

## Land and close down

1. Land the drone:
   `ros2 service call /pacer_node/land std_srvs/srv/Trigger`
2. Wait for the motors to stop in the Gazebo window.
3. Press Ctrl+C once in the script window (or in windows 3, 2, 1 in that order).

## If something looks wrong

- No `/fmu/out/...` topics: the translator started late - restart with run_all.sh.
- "Denying Arm": run the one-time settings from Installation Manual Step 6 again.
- Battery tones mid-flight: run `param set SIM_BAT_DRAIN 0` and `param save` in the pxh> shell.
- Lap times slowly grow: your computer is busy - close other apps.
- cross_track_error silent: normal unless the drone is actively pacing laps.

Golden rule: land first, stop second, ask questions third.
