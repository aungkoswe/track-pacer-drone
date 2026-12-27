# Track Pacer Drone

A simulated **pacing drone** that flies itself around a standard 400-metre athletics
oval at exactly **60 seconds per lap** - like a pacer for runners, but in the air.
The whole system runs on one Ubuntu computer using PX4 (the autopilot that real
drones use), Gazebo (a realistic 3-D simulator) and ROS 2 (the robot toolbox).
Nothing here can crash anything: it is all software, all safe, all on your screen.

This repository is built for **complete beginners**. If you can open a window and
type, you can fly this drone.

[![Track Pacer Drone flying over the running track - click to watch the video](screenshots/drone_track_hero.png)](video/flight_demo.mp4)

*Click the picture above to open the flight video.*

---

## 1. Watch it fly (60-second video)

Click a link below - GitHub opens the video in your browser, press the play button:

- **[Watch the flight video (MP4)](video/flight_demo.mp4)** - plays directly on GitHub
- **[Original recording (WebM)](video/flight_demo.webm)** - same flight, original format

What you will see: the drone lifts off, flies to the south-west corner of the red
track, then paces lap after lap at 6.67 m/s while the camera follows it.

## 2. Read the manuals (click any file below)

| Click this file | What it gives you |
|------|-------------------|
| **[Installation_Manual.pdf](Installation_Manual.pdf)** | 7 steps to install everything on a fresh Ubuntu 22.04 machine. Every command is written out, every step shows what you should see. About 60 minutes. |
| **[Operation_Manual.pdf](Operation_Manual.pdf)** | How to fly: start the system, watch the laps, change speed and altitude live, land safely. Plus a cheat-sheet page and a plain-language glossary. |
| **[OPERATION_PROCEDURE.md](OPERATION_PROCEDURE.md)** | The whole flight as a short text checklist you can keep open on the side. |

Clicking a PDF opens it right here on GitHub - use the **Download** button (top
right of the file page) to save a copy on your computer.

## 3. Get the code onto your computer (first time only - do this ONCE)

The manuals use the folder `~/track_pacer_ws` everywhere. These three commands
put the project exactly there. Open a terminal (press **Ctrl+Alt+T**) and type:

```bash
cd ~
git clone https://github.com/aungkoswe/track-pacer-drone.git
mv track-pacer-drone/software/track_pacer_ws ~/track_pacer_ws
```

That is it. From now on, every command in the manuals and in
`~/track_pacer_ws/README.md` works exactly as written.

Prefer downloading a file instead? Click the green **Code** button at the top of
this page, choose **Download ZIP**, extract it, then move the folder
`track-pacer-drone-main/software/track_pacer_ws` to your home folder the same way:

```bash
mv ~/Downloads/track-pacer-drone-main/software/track_pacer_ws ~/track_pacer_ws
```

(The browser zip file usually lands in `~/Downloads`.)

## 4. Fly it yourself in three lines

```bash
# after installing (see Installation_Manual.pdf)
cd ~/track_pacer_ws
./scripts/run_all.sh
```

That single script starts the world, the translator and the coach, waits for them
to connect, arms the drone and begins pacing. Press Ctrl+C once to land-safe stop.

**Beginner-friendly safety net built in:** before starting anything, the script
checks that ROS 2, PX4, the translator and the built workspace are all in place.
If something is missing it prints `NOT READY TO FLY YET` and tells you the exact
STEP of the Installation Manual that fixes it - no scary technical errors.

## 5. What am I looking at? (the system in one picture)

![The five parts of the system](screenshots/diag_system.png)

Five small programs pass messages in a chain: the **Gazebo** world flies the drone,
the **PX4** autopilot keeps it stable, the **bridge agent** translates between the
brain and the coach, **ROS 2** carries the messages, and the **Track Pacer** coach
program decides where to fly. The manuals explain each part with zero jargon.

## 6. Gallery (click any picture to open it full-size)

| | |
|---|---|
| [![Gazebo start](screenshots/01_gazebo_start.jpg)](screenshots/01_gazebo_start.jpg) | [![Takeoff](screenshots/02_takeoff.jpg)](screenshots/02_takeoff.jpg) |
| *The drone waiting on the ground in Gazebo* | *Lifting off to 5 metres* |
| [![Pacing curve](screenshots/03_pacing_curve.jpg)](screenshots/03_pacing_curve.jpg) | [![On pace](screenshots/05_on_pace.jpg)](screenshots/05_on_pace.jpg) |
| *Pacing the red curve of the oval* | *Locked on the lane-1 line at 6.67 m/s* |
| [![Pacing the back straight](screenshots/04_pacing_track.jpg)](screenshots/04_pacing_track.jpg) | |
| *Full speed down the back straight* | |

![Mission timeline](screenshots/diag_flow.png)

More pictures live in the [screenshots/](screenshots/) folder.

## 7. What is in this repository (every line is clickable)

| Click this | What it is |
|---------------|------------|
| [Installation_Manual.pdf](Installation_Manual.pdf) | Full beginner installation guide (7 steps) |
| [Operation_Manual.pdf](Operation_Manual.pdf) | Full beginner flight guide (6 steps + cheat sheet + glossary) |
| [OPERATION_PROCEDURE.md](OPERATION_PROCEDURE.md) | One-page flight checklist in plain text |
| [video/flight_demo.mp4](video/flight_demo.mp4) | The 63-second demo flight (MP4, plays on GitHub) |
| [video/flight_demo.webm](video/flight_demo.webm) | The same flight, original WebM recording |
| [screenshots/](screenshots/) | Real screenshots and explainer diagrams |
| [software/track_pacer_ws/](software/track_pacer_ws/) | The complete source code (ROS 2 workspace, ready to build) |
| [software/track_pacer_ws/README.md](software/track_pacer_ws/README.md) | The full technical README of the workspace itself |

## 8. Questions beginners always ask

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
