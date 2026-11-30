#!/usr/bin/env bash
# End-to-end check of record -> replay -> analyze without a Vicon: the 2.0 sim
# driver stands in for the 2.0 Vicon driver (/v2/rigid_bodies) and
# old_driver_emulator.py for the pre-2.0 driver (/rigid_bodies).
# Known truths to look for in the report: stamp offset about -latency (-4 ms),
# about 2% repeated frames in the old stream only, about 1% dropped frames.
#
# Usage: selftest.sh <work_dir> [seconds]
set -euo pipefail
set -m  # job control: each background job gets its own process group, so
        # "kill -INT -- -PGID" reaches the program behind the in_ws wrapper.
        # Every command reads stdin from /dev/null (in_ws): under set -m a script's
        # jobs, foreground ones included, do not own the terminal, and a job that
        # touches it (ros2 bag's keyboard handler) is stopped by SIGTTOU.
WORK=${1:?usage: selftest.sh <work_dir> [seconds]}
SECS=${2:-30}
HERE=$(dirname "$(realpath "$0")")
ROS_SETUP=${ROS_SETUP:-/opt/ros/jazzy/setup.bash}
NEW_SETUP=${NEW_SETUP:-$HOME/mocap_port_ws/install/setup.bash}
export ROS_DOMAIN_ID=${COMPARE_DOMAIN_ID:-79}
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
mkdir -p "$WORK"
[[ -e "$WORK/record" ]] && { echo "$WORK/record exists" >&2; exit 1; }
stop() { for p in "$@"; do kill -INT -- "-$p" 2>/dev/null || true; done
         for p in "$@"; do wait "$p" 2>/dev/null || true; done; }
in_ws() { bash -c "set +u; source $ROS_SETUP; source $NEW_SETUP; exec \"\$@\"" _ "$@" </dev/null; }

pids=()
trap '[[ ${#pids[@]} -gt 0 ]] && stop "${pids[@]}"' EXIT
in_ws ros2 launch mocap4r2_sim_driver sim_driver.launch.yaml namespace:=v2 autostart:=activate \
  rviz:=false params_file:="$HERE/sim_scene.yaml" >"$WORK/sim.log" 2>&1 </dev/null &
pids+=($!)
in_ws python3 -P "$HERE/old_driver_emulator.py" >"$WORK/emulator.log" 2>&1 </dev/null &
pids+=($!)
# ros2 topic echo fails at once on a not-yet-discovered topic: retry.
in_ws timeout 30 bash -c 'until ros2 topic echo --once /rigid_bodies >/dev/null 2>&1; do sleep 0.5; done'
in_ws timeout $((SECS + 5)) ros2 bag record -o "$WORK/record" --topics /rigid_bodies /v2/rigid_bodies \
  /diagnostics >"$WORK/record.log" 2>&1 || true
stop "${pids[@]}"; pids=()

"$HERE/../replay.sh" "$WORK/record" "$WORK/replay"
in_ws python3 -P "$HERE/../analyze.py" "$WORK/record" "$WORK/replay"
