# Track Pacer — PX4 SITL / Gazebo / ROS 2 Humble (Phase 1)

A software-only simulation of a programmable athletic **pacing drone**: a PX4
multicopter flies a standard **IAAF 400 m oval** (two 84.39 m straights and two
semicircular curves, R = 36.80 m in lane 1) at a controlled speed in
**PX4 Software-in-the-Loop** + **Gazebo Classic**, commanded from
**ROS 2 Humble** in **C++17** over **uXRCE-DDS**.

```
┌──────────────────────────┐        ┌───────────────────────┐        ┌─────────────────────────────┐
│  Terminal 1              │        │  Terminal 2           │        │  Terminal 3                 │
│  PX4 SITL (x500)         │        │  MicroXRCEAgent       │        │  track_pacer (this repo)    │
│  + Gazebo Classic GUI    │◄──────►│  UDP :8888            │◄──────►│  pacer_node (ROS 2 C++)     │
│                          │        │                       │        │                             │
│  pxh> shell              │        │  /fmu/in/*  (into PX4)│        │  /fmu/in/offboard_control_  │
│  sensors, EKF2, MC       │        │  /fmu/out/* (from PX4)│        │       mode, trajectory_     │
│  position controller     │        │  uORB <-> DDS bridge  │        │       setpoint, vehicle_    │
└──────────────────────────┘        └───────────────────────┘        │       command               │
                                                                     └─────────────────────────────┘
```

## 1. Track geometry (lane 1, exactly 400.00 m)

| Item            | Value                          |
|-----------------|--------------------------------|
| Straights       | 2 × 84.39 m = 168.78 m         |
| Curve radius    | 36.50 m curb + 0.30 m lane-1 measurement offset = **36.80 m** |
| Curves          | 2 × π × 36.80 m = 231.22 m     |
| **Total lap**   | **400.00 m**                   |

The path is parametrised by arc length `s ∈ [0, 400)` and traced
counter-clockwise (standard race direction), starting at the south-west
corner. `TrackGeometry::pointAt(s)` returns position + tangent yaw; the node
commands `TrajectorySetpoint` with **position + velocity feed-forward + yaw**,
which PX4's position controller tracks with the velocity used as FF.

Default mission: 1 lap = 60 s → 6.67 m/s ground speed, 5 m altitude.

## 2. Prerequisites

- Ubuntu **22.04 LTS** (desktop, working OpenGL for the Gazebo GUI)
- ~20 GB free disk, ≥ 4 CPU cores
- User in `sudo` group
- Internet access for cloning

## 3. Get this workspace onto your computer (first time only)

This workspace lives inside the bigger **track-pacer-drone** repository, under
`software/`. The rest of this document (and both PDF manuals) expect it at
`~/track_pacer_ws`. Put it there once with three commands:

```bash
cd ~
git clone https://github.com/aungkoswe/track-pacer-drone.git
mv track-pacer-drone/software/track_pacer_ws ~/track_pacer_ws
```

(Or download the ZIP from the GitHub page - green **Code** button - extract it,
and move `track-pacer-drone-main/software/track_pacer_ws` the same way.)

## 4. Install ROS 2 Humble

```bash
sudo apt install software-properties-common curl -y
sudo add-apt-repository universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo apt update
sudo apt install ros-humble-desktop ros-dev-tools -y
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

Verify: `ros2 --help` prints usage.

## 5. Install PX4 v1.14 toolchain + Gazebo Classic

> PX4 **v1.14.0** is pinned: `px4_msgs` on `release/1.14` matches the message
> definitions exactly. Mixing versions causes silent incompatibilities.

```bash
git clone -b v1.14.0 https://github.com/PX4/PX4-Autopilot.git --recursive
cd PX4-Autopilot
bash ./Tools/setup/ubuntu.sh        # installs toolchain + Gazebo (classic + gz)
# log out & back in (group changes), then verify:
gazebo --version                     # Gazebo Classic 11.x
```

If `gazebo` is still missing: `sudo apt install gazebo -y`.

First build + smoke test (compiles for 10–20 min, then opens Gazebo):

```bash
cd ~/PX4-Autopilot
make px4_sitl gazebo
```

You should see the x500 quad on the ground and the `pxh>` shell. Type
`shutdown` or press CTRL-C to exit.

## 6. Install the Micro-XRCE-DDS-Agent

```bash
cd ~/track_pacer_ws
./scripts/install_prereqs.sh
```

(Or manually: clone `eProsima/Micro-XRCE-DDS-Agent`, `cmake .. && make &&
sudo make install`.) Verify: `MicroXRCEAgent udp4 -p 8888` starts and waits.

## 7. Build this workspace

This repository **is** a colcon workspace:

```bash
cd ~/track_pacer_ws
# The px4_msgs message package is ALREADY INCLUDED in src/px4_msgs -
# no need to clone it. Only if that folder is missing, run:
#   git clone -b release/1.14 https://github.com/PX4/px4_msgs.git src/px4_msgs
rosdep install --from-paths src --ignore-src -r -y   # apt deps (px4_msgs builds from source)
colcon build --symlink-install
source install/setup.bash        # add to ~/.bashrc too
```

## 8. Add the visual track oval (optional, recommended for demos)

```bash
python3 scripts/gen_track_model.py ~/PX4-Autopilot --patch-empty-world
```

Writes `models/track_oval` + `worlds/track.world` into the PX4 tree and patches
`empty.world` (a `.bak` backup is kept), so the plain `make px4_sitl gazebo`
now draws the red 400 m oval with a white lane-1 line. If you prefer not to
patch `empty.world`, omit the flag and run `make px4_sitl gazebo_track`
(works on builds that auto-generate world targets; otherwise use the patch).

## 9. One-time SITL configuration

Start `make px4_sitl gazebo` once and in the `pxh>` shell:

```
param set COM_RCL_EXCEPT 4     # v1.14 bit meanings: 1=Mission, 2=Hold, 4=OFFBOARD
param save                     # persists across SITL restarts
```

> **v1.14 gotcha:** on PX4 v1.14 the OFFBOARD exception is bit 2, i.e. the
> value **4**. Older instructions that say `COM_RCL_EXCEPT 2` set the **Hold**
> bit instead — arming in OFFBOARD without an RC transmitter is then still
> rejected ("Denying Arm") and the drone never takes off.
> (PX4 v1.14 SITL also boots with `COM_RC_IN_MODE 1` — RC checks disabled —
> which is why arming in SITL works; on real hardware the `COM_RCL_EXCEPT 4`
> setting is mandatory.)

Verify the bridge and parameters before flying:

```
uxrce_dds_client status         # pxh> — must say 'running' / connected
param show COM_RCL_EXCEPT       # must print 4
```

## 10. Run the simulation (3 terminals)

| Terminal | Command |
|----------|---------|
| 1 | `cd ~/PX4-Autopilot && make px4_sitl gazebo` — wait for `pxh>` |
| 2 | `MicroXRCEAgent udp4 -p 8888` — wait for datareader lines |
| 3 | `cd ~/track_pacer_ws && source install/setup.bash && ros2 launch track_pacer track_sim.launch.py` |

or all at once: `./scripts/run_all.sh`

**Expected console output (terminal 3):**

```
[INFO] track_pacer ready: lap 400.00 m | target lap 60.00 s (6.67 m/s) | counter-clockwise | altitude 5.0 m | laps 0
[INFO] holding at (0.00, 0.00, 0.00) - streaming setpoints for OFFBOARD
[INFO] requesting ARM ... (arming_state=1 pre_flight=1 nav_state=14)
[INFO] armed (confirmed via vehicle_status)
[INFO] OFFBOARD mode confirmed via vehicle_status
[INFO] offboard engaged and armed - flying to the track start corner
[INFO] reached start line - pacing 6.67 m/s along the oval
[INFO] lap 1 complete
```

In Gazebo you will see the quad take off, fly to the south-west corner, then
pace the oval continuously.

## 11. Control and verify live

```bash
ros2 topic list                        # /fmu/in/... and /fmu/out/... + pacer topics
ros2 topic echo /pacer_node/lap_times              # finished laps [s]
ros2 topic echo /pacer_node/cross_track_error      # path tracking [m]
ros2 param set /pacer_node/target_lap_time 59.0    # live lap-time change (Phase 2 hook)
ros2 param set /pacer_node/altitude 8.0
ros2 service call /pacer_node/land std_srvs/srv/Trigger   # stop & land
```

Stop pacing: CTRL-C on terminal 3 → PX4 detects OFFBOARD stream loss and
engages its configured failsafe (hold/land). For a clean stop use the land
service first. QGroundControl (optional) auto-connects to SITL on UDP 14550.

## 12. Parameters (`config/track_params.yaml`)

| Parameter          | Default | Meaning                                    |
|--------------------|---------|--------------------------------------------|
| `straight_length`  | 84.39   | straightaway [m]                           |
| `curve_radius`     | 36.50   | curb-side radius [m]                       |
| `lane_offset`      | 0.30    | outward measurement offset [m]             |
| `target_lap_time`  | 60.0    | seconds per lap (live-adjustable)          |
| `laps`             | 0       | laps before auto-land, 0 = forever         |
| `altitude`         | 5.0     | pacing altitude AGL [m]                    |
| `clockwise`        | false   | direction of travel                        |
| `max_speed`        | 18.0    | clamp on derived speed [m/s]               |
| `loop_rate`        | 50.0    | OFFBOARD setpoint rate [Hz]                |
| `start_delay`      | 12.0    | wait before OFFBOARD request [s]           |

## 13. Roadmap hooks (Phase 2+)

- **Programmable lap times** → already live: `ros2 param set ... target_lap_time`
- **Consistent speed control** → add curvature-aware speed profile in
  `controlLoop()` (per-lap telemetry already measured)
- **Timing accuracy & repeatability** → `~/lap_times`, `~/cross_track_error`
  topics; record with `ros2 bag record` and analyse/plot
- **Simple lap-time interface** → thin UI publishing parameter changes
  (rqt panel or small web dashboard)
- **Performance reports** → CSV/graph generator on top of the recorded bag

## 14. Troubleshooting

| Symptom | Fix |
|---------|-----|
| No `/fmu/out/...` topics in `ros2 topic list` | Start the agent **before/with** PX4; in `pxh>`: `uxrce_dds_client status`; restart agent |
| OFFBOARD/arm rejected | Ensure setpoint stream (`ros2 topic hz /fmu/in/trajectory_setpoint` ≈ 50 Hz); set `COM_RCL_EXCEPT 4` (v1.14: 4 = OFFBOARD bit; 2 = Hold) |
| Terminal 3 loops on "requesting ARM ..." | RC-less arming: `param set COM_RCL_EXCEPT 4` + `param save` in the PX4 shell; check `/fmu/out/vehicle_status` exists |
| PX4 terminal repeats "Denying Arm" | Same as above — v1.14 OFFBOARD bit is **4**; node must be in OFFBOARD before ARM (v5 sequence does this automatically) |
| Battery failsafe mid-demo | `param set COM_LOW_BAT_ACT 0` and `param save` |
| `make px4_sitl gazebo_track` unknown target | Use `--patch-empty-world` (step 7) |
| Lap times drift under heavy CPU | Gazebo real-time factor < 1; close other apps; Phase 2 will add sim-time timing |

## 15. Repository layout

```
track_pacer_ws/
├── README.md                        ← this file
├── scripts/
│   ├── install_prereqs.sh           ← builds Micro-XRCE-DDS-Agent
│   ├── fastdds_udp_only.xml         ← DDS hardening profile (used by run_all.sh)
│   ├── gen_track_model.py           ← paints the 400 m oval in Gazebo
│   └── run_all.sh                   ← one-shot demo launcher (with preflight checks)
└── src/
    ├── px4_msgs/                    ← PX4 v1.14 message definitions (already included)
    └── track_pacer/
        ├── CMakeLists.txt
        ├── package.xml
        ├── config/track_params.yaml
        ├── launch/track_sim.launch.py
        ├── include/track_pacer/
        │   ├── track_geometry.hpp   ← 400 m oval arc-length parametrisation
        │   └── pacer_node.hpp
        └── src/
            ├── track_geometry.cpp
            └── pacer_node.cpp       ← offboard state machine + lap telemetry
```

## 16. License

MIT for everything in this repository. PX4, Gazebo and ROS 2 keep their own
licenses.

