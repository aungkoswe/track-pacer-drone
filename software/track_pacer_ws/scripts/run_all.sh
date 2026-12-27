#!/usr/bin/env bash
# One-shot Phase 1 demo launcher: PX4 SITL (Gazebo Classic) + uXRCE-DDS agent
# + the track_pacer ROS 2 node.  Press CTRL-C to stop everything.
#
#   ./scripts/run_all.sh                # defaults: ~/PX4-Autopilot, ~/track_pacer_ws
#   PX4_DIR=/path/to/px4 ./scripts/run_all.sh
#
# NOTE: do NOT add `-u` to `set`.  ROS 2 / ament / colcon setup scripts
# reference variables that are intentionally unset while being sourced
# (AMENT_TRACE_SETUP_FILES, ...).  Under `set -u` bash aborts them with
# "<VAR>: unbound variable".  This is a known ROS 2 incompatibility.
set -o pipefail

PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
WS_DIR="${WS_DIR:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"

# Start clean: kill any leftovers from a previous run so exactly ONE agent
# and ONE pacer node exist.  (Leftover nodes caused the phantom
# "Armed by internal command / Takeoff detected" seen before the real node.)
pkill -f MicroXRCEAgent 2>/dev/null
pkill -f pacer_node     2>/dev/null
sleep 1

for f in /opt/ros/humble/setup.bash "$WS_DIR/install/setup.bash"; do
  # shellcheck disable=SC1090
  source "$f" || { echo "missing: $f (build the workspace first)"; exit 1; }
done

# Reset the ros2 CLI daemon so a wedged daemon from an earlier session cannot
# poison this run (fixes "rcl node's context is invalid" leftovers).
ros2 daemon stop >/dev/null 2>&1 || true

# ---- DDS transport hardening -------------------------------------------
# Fast DDS also uses a Shared-Memory transport for same-host participants.
# Inside VirtualBox, SHM stalls when other ROS 2 CLI tools start/stop in a
# second terminal, PX4 stops seeing setpoints for > 0.5 s, and the offboard
# loss failsafe kicks in ("Failsafe activated / OFFBOARD lost" bursts).
# The UDP-only profile removes the SHM transport for every participant this
# script starts (agent, node, launch).
FASTDDS_XML="${WS_DIR}/scripts/fastdds_udp_only.xml"
if [[ -f "${FASTDDS_XML}" ]]; then
  export FASTRTPS_DEFAULT_PROFILES_FILE="${FASTDDS_XML}"
  echo "Fast DDS: UDP-only profile enabled: ${FASTDDS_XML}"
else
  echo "NOTE: ${FASTDDS_XML} not found - Fast DDS SHM transport stays enabled."
  echo "      Copy scripts/fastdds_udp_only.xml into the workspace to harden."
fi

cleanup() {
  echo; echo "shutting down ..."
  [[ -n "${PX4_PID:-}" ]]   && kill "${PX4_PID}" 2>/dev/null
  [[ -n "${AGENT_PID:-}" ]] && kill "${AGENT_PID}" 2>/dev/null
  # belt and braces: kill anything the background make / launch left behind
  pkill -f "bin/px4"      2>/dev/null
  pkill -f MicroXRCEAgent 2>/dev/null
  pkill -f pacer_node     2>/dev/null
  wait 2>/dev/null
}
trap cleanup EXIT INT TERM

# 1) DDS bridge
MicroXRCEAgent udp4 -p 8888 &
AGENT_PID=$!

# 2) PX4 SITL + Gazebo Classic (first run compiles for a few minutes)
cd "${PX4_DIR}" || exit 1
make px4_sitl gazebo &
PX4_PID=$!

# 3) Wait until PX4 is actually on DDS instead of a blind sleep.
#    A fixed "sleep 25" fires too early on the first run, when make is
#    still compiling, and wastes a minute on every later run.
echo "waiting for PX4 to expose /fmu topics on DDS (up to 600 s) ..."
dds_ok=0
for i in $(seq 1 600); do
  if ros2 topic list 2>/dev/null | grep -q "^/fmu/out/vehicle_status$"; then
    echo "DDS bridge up after ${i} s - PX4 topics are visible"
    dds_ok=1
    break
  fi
  sleep 1
done
if [[ "${dds_ok}" -ne 1 ]]; then
  echo "ERROR: /fmu/out/vehicle_status not seen after 600 s."
  echo "Check the 'make px4_sitl gazebo' output above for build errors."
  exit 1
fi

# SITL battery (one-time fix, PX4 pxh> shell): the SIMULATED battery drains
# (SIM_BAT_DRAIN, default 0.02) and can flicker below the critical threshold
# under race-pace load. That activates PX4's low-battery failsafe, which yanks
# the drone out of OFFBOARD mid-lap ("Failsafe activated" + battery tone
# bursts, seen in the field on 2026-12-27). Silence it once; param save
# persists it across boots:
echo "Reminder (one-time, PX4 pxh> shell): param set SIM_BAT_DRAIN 0 && param save"

# Small head start for EKF to converge.  The pacer node also gates arming
# on its own preflight check (that is why arm now succeeds on attempt 1),
# so this only shortens the node's waiting time.
sleep 5

# 4) ROS 2 pacer node (foreground; CTRL-C stops everything via the trap)
ros2 launch track_pacer track_sim.launch.py
