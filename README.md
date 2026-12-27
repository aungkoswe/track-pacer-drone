# Track Pacer Drone

A simulated **pacing drone** that flies itself around a standard 400-metre athletics
oval at exactly **60 seconds per lap** - like a pacer for runners, but in the air.
The whole system runs on one Ubuntu computer using PX4 (the autopilot that real
drones use), Gazebo (a realistic 3-D simulator) and ROS 2 (the robot toolbox).
Nothing here can crash anything: it is all software, all safe, all on your screen.

This repository is built for **complete beginners**. If you can open a window and
type, you can fly this drone.

![Track Pacer Drone flying over the running track](screenshots/drone_track_hero.png)

---

## 1. Watch it fly (60-second video)

Click a file below and press play on the GitHub page:

- **video/flight_demo.mp4** - MP4 version (plays on GitHub directly)
- **video/flight_demo.webm** - original recording, same flight

What you will see: the drone lifts off, flies to the south-west corner of the red
track, then paces lap after lap at 6.67 m/s while the camera follows it.

## 2. Read the manuals (everything is explained, step by step)

| File | What it gives you |
|------|-------------------|
| **Installation_Manual.pdf** | 7 steps to install everything on a fresh Ubuntu 22.04 machine. Every command is written out, every step shows what you should see. About 60 minutes. |
| **Operation_Manual.pdf** | How to fly: start the system, watch the laps, change speed and altitude live, land safely. Plus a cheat-sheet page and a plain-language glossary. |
| **OPERATION_PROCEDURE.md** | The whole flight as a short text checklist you can keep open on the side. |

Just click a PDF in the file list above and GitHub shows it right in the browser.

## 3. Fly it yourself in three lines

```bash
# after installing (see Installation_Manual.pdf)
cd ~/track_pacer_ws
./scripts/run_all.sh
```

That single script starts the world, the translator and the coach, waits for them
to connect, arms the drone and begins pacing. Press Ctrl+C once to land-safe stop.

## 4. What am I looking at? (the system in one picture)

![The five parts of the system](screenshots/diag_system.png)

Five small programs pass messages in a chain: the **Gazebo** world flies the drone,
the **PX4** autopilot keeps it stable, the **bridge agent** translates between the
brain and the coach, **ROS 2** carries the messages, and the **Track Pacer** coach
program decides where to fly. The manuals explain each part with zero jargon.

## 5. Gallery (real screenshots from the demo flight)

| | |
|---|---|
| ![Gazebo start](screenshots/01_gazebo_start.jpg) | ![Takeoff](screenshots/02_takeoff.jpg) |
| *The drone waiting on the ground in Gazebo* | *Lifting off to 5 metres* |
| ![Pacing curve](screenshots/03_pacing_curve.jpg) | ![On pace](screenshots/05_on_pace.jpg) |
| *Pacing the red curve of the oval* | *Locked on the lane-1 line at 6.67 m/s* |
| ![Pacing the back straight](screenshots/04_pacing_track.jpg) | |
| *Full speed down the back straight* | |

![Mission timeline](screenshots/diag_flow.png)

## 6. What is in this repository

| Folder / file | What it is |
|---------------|------------|
| `Installation_Manual.pdf` | Full beginner installation guide (7 steps) |
| `Operation_Manual.pdf` | Full beginner flight guide (6 steps + cheat sheet + glossary) |
| `OPERATION_PROCEDURE.md` | One-page flight checklist in plain text |
| `video/` | The 63-second demo flight, MP4 + original WebM |
| `screenshots/` | Real screenshots and explainer diagrams |
| `software/track_pacer_ws/` | The complete source code (ROS 2 workspace, ready to build) |

## 7. Questions beginners always ask

**Do I need to know how to code?**
No. You copy, paste and press Enter. Every command is printed in the manuals.

**Can this break my computer?**
No. It is a simulation. The drone, the track and the wind are all software.

**Do I need a drone or a remote control?**
No hardware at all. The drone is a program, the remote control is your keyboard.

**What specs does my computer need?**
Ubuntu 22.04, 4 CPU cores, 8 GB RAM, 20 GB free disk. A VirtualBox virtual machine
works too if you give it 4 cores and 8 GB.

**How accurate is the lap timing?**
A real recorded session: six laps measured at 60.028, 59.989, 60.010, 59.992,
60.008 and 60.010 seconds - every lap within 0.03 seconds of target.

**Can I change the speed while it flies?**
Yes - that is the fun part. `ros2 param set /pacer_node/target_lap_time 59.0`
and it speeds up instantly. Operation Manual Step 5 shows how.

---

*Project owner: Aung Koswe - github.com/aungkoswe*
*Manuals generated in December 2026 for the PX4 v1.14 / ROS 2 Humble stack.*
