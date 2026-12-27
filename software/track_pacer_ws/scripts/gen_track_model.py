#!/usr/bin/env python3
"""Generate a visual 400 m athletics track for the Gazebo Classic simulator.

Creates, inside a PX4-Autopilot checkout:
  Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/track_oval/model.config
  Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/track_oval/model.sdf
  Tools/simulation/gazebo-classic/sitl_gazebo-classic/worlds/track.world

and optionally patches worlds/empty.world (a .bak backup is made once) so the
track shows up with the plain `make px4_sitl gazebo` target.

Coordinate note: the ROS node commands the drone in the PX4 local NED frame
(x = north, y = east). Gazebo Classic worlds are ENU (x = east, y = north),
so the visual oval is written in ENU coordinates:  ENU_x = y_ned, ENU_y = x_ned.

Usage:
  python3 gen_track_model.py ~/PX4-Autopilot
  python3 gen_track_model.py ~/PX4-Autopilot --patch-empty-world
"""

import argparse
import math
import os
import shutil
import sys

# Must mirror config/track_params.yaml
STRAIGHT = 84.39       # straightaway length [m]
RADIUS = 36.80         # curve radius incl. lane offset (36.50 + 0.30) [m]
SEG_LEN = 1.5          # length of one visual box [m]
BAND_W = 1.6           # width of the painted track band [m]
BAND_H = 0.05          # thickness of the band [m]
COLOR_TRACK = "0.72 0.13 0.13 1"    # red rubber
COLOR_LINES = "0.93 0.93 0.93 1"    # white markings


def point_at(s: float, offset: float = 0.0):
    """Arc-length parametrisation - identical math to TrackGeometry (NED).

    `offset` moves the point `offset` metres inward (toward the track centre).
    Note: on curves this changes the local arc length slightly; for visuals
    that approximation is perfectly fine.
    """
    arc = math.pi * RADIUS
    s1 = STRAIGHT
    s2 = s1 + arc
    s3 = s2 + STRAIGHT
    total = s3 + arc
    s = s % total
    if s < s1:
        # Straight 1, y = -R: inward is +y
        return (-0.5 * STRAIGHT + s, -RADIUS + offset, 0.0)
    if s < s2:
        # Curve 1 around centre (+S/2, 0)
        th = -math.pi / 2.0 + (s - s1) / RADIUS
        r = RADIUS - offset
        return (0.5 * STRAIGHT + r * math.cos(th),
                r * math.sin(th),
                th + math.pi / 2.0)
    if s < s3:
        # Straight 2, y = +R: inward is -y
        return (0.5 * STRAIGHT - (s - s2), RADIUS - offset, math.pi)
    # Curve 2 around centre (-S/2, 0)
    th = math.pi / 2.0 + (s - s3) / RADIUS
    r = RADIUS - offset
    return (-0.5 * STRAIGHT + r * math.cos(th),
            r * math.sin(th),
            th + math.pi / 2.0)


def ned_to_enu(x: float, y: float, yaw: float):
    """Map NED (north, east, yaw-from-north) -> ENU (east, north, yaw-from-east)."""
    return (y, x, math.pi / 2.0 - yaw)


def build_visuals() -> str:
    """Return the <visual> block list for the model.sdf."""
    total = 2.0 * (STRAIGHT + math.pi * RADIUS)
    n = int(round(total / SEG_LEN))
    chunks = []

    # Track band (red rubber look), flat on the ground (z is ENU up).
    for i in range(n):
        s_ned = i * total / n
        x_ned, y_ned, yaw_ned = point_at(s_ned)
        x_e, y_n, yaw_e = ned_to_enu(x_ned, y_ned, yaw_ned)
        chunks.append(f"""
    <visual name="band_{i}">
      <pose>{x_e:.3f} {y_n:.3f} {BAND_H / 2.0:.3f} 0 0 {yaw_e:.4f}</pose>
      <geometry>
        <box><size>{SEG_LEN + 0.05:.2f} {BAND_W:.2f} {BAND_H:.2f}</size></box>
      </geometry>
      <material><ambient>{COLOR_TRACK}</ambient><diffuse>{COLOR_TRACK}</diffuse></material>
    </visual>""")

    # Lane-1 line: a thinner white ring offset 0.30 m inward.
    inner_len = 2.0 * (STRAIGHT + math.pi * (RADIUS - 0.30))
    n_inner = int(round(inner_len / SEG_LEN))
    for i in range(n_inner):
        s_ned = i * inner_len / n_inner
        x_ned, y_ned, yaw_ned = point_at(s_ned, offset=0.30)
        x_e, y_n, yaw_e = ned_to_enu(x_ned, y_ned, yaw_ned)
        chunks.append(f"""
    <visual name="line_{i}">
      <pose>{x_e:.3f} {y_n:.3f} {BAND_H / 2.0 + 0.01:.3f} 0 0 {yaw_e:.4f}</pose>
      <geometry>
        <box><size>{SEG_LEN + 0.05:.2f} 0.15 0.02</size></box>
      </geometry>
      <material><ambient>{COLOR_LINES}</ambient><diffuse>{COLOR_LINES}</diffuse></material>
    </visual>""")

    return "\n".join(chunks)


MODEL_CONFIG = """<?xml version="1.0"?>
<model>
  <name>track_oval</name>
  <version>1.0</version>
  <sdf version="1.6">model.sdf</sdf>
  <author>
    <name>track_pacer</name>
    <email>pacer@example.com</email>
  </author>
  <description>
    Visual-only 400 m athletics oval (84.39 m straights, R = 36.80 m curves).
    Ground painted in the ENU world frame to match the PX4 NED flight path.
  </description>
</model>
"""


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("px4_dir", help="path to the PX4-Autopilot checkout")
    parser.add_argument(
        "--patch-empty-world", action="store_true",
        help="insert the track into worlds/empty.world (backup kept as empty.world.bak)")
    args = parser.parse_args()

    sim_dir = os.path.join(
        args.px4_dir, "Tools", "simulation", "gazebo-classic", "sitl_gazebo-classic")
    model_dir = os.path.join(sim_dir, "models", "track_oval")
    worlds_dir = os.path.join(sim_dir, "worlds")

    if not os.path.isdir(sim_dir):
        print(f"ERROR: Gazebo Classic tree not found under {args.px4_dir}", file=sys.stderr)
        return 1

    os.makedirs(model_dir, exist_ok=True)

    sdf = f"""<?xml version="1.0"?>
<sdf version="1.6">
  <model name="track_oval">
    <static>true</static>
    <link name="track">
{build_visuals()}
    </link>
  </model>
</sdf>
"""

    with open(os.path.join(model_dir, "model.config"), "w", encoding="utf-8") as f:
        f.write(MODEL_CONFIG)
    with open(os.path.join(model_dir, "model.sdf"), "w", encoding="utf-8") as f:
        f.write(sdf)

    world = """<?xml version="1.0"?>
<sdf version="1.6">
  <world name="track_world">
    <include><uri>model://sun</uri></include>
    <include><uri>model://ground_plane</uri></include>
    <include><uri>model://track_oval</uri></include>
  </world>
</sdf>
"""
    with open(os.path.join(worlds_dir, "track.world"), "w", encoding="utf-8") as f:
        f.write(world)

    if args.patch_empty_world:
        empty_world = os.path.join(worlds_dir, "empty.world")
        backup = empty_world + ".bak"
        if not os.path.exists(backup):
            shutil.copy2(empty_world, backup)
        with open(empty_world, "r", encoding="utf-8") as f:
            content = f.read()
        if "model://track_oval" not in content:
            content = content.replace(
                "</world>", "    <include><uri>model://track_oval</uri></include>\n  </world>")
            with open(empty_world, "w", encoding="utf-8") as f:
                f.write(content)
            print("patched empty.world (backup: empty.world.bak)")

    print(f"wrote {model_dir}/model.sdf")
    print(f"wrote {worlds_dir}/track.world")
    print("run:  make px4_sitl gazebo_track   (or the patched: make px4_sitl gazebo)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

