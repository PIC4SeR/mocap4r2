#!/usr/bin/env bash
# Record the pre-2.0 and the 2.0 Vicon driver side by side (two DataStream
# clients on the same Vicon) into one bag:
#   /rigid_bodies     mocap4r2_msgs/RigidBodies         old driver (OLD_SETUP)
#   /v2/rigid_bodies  mocap4r2_interfaces/RigidBodies   2.0 driver (NEW_SETUP)
#   /diagnostics      2.0 driver frame rate, drops, latency
#
# Usage: record.sh <output_bag_dir> [extra topics...]
#
# Runs on its own ROS domain (default 77, localhost only) so it never adds a
# second /rigid_bodies publisher to a running experiment. Ctrl-C to stop.
set -euo pipefail
set -m  # job control: each background job gets its own process group, so
        # "kill -INT -- -PGID" reaches the program behind the in_ws wrapper.
        # Every command reads stdin from /dev/null (in_ws): under set -m a script's
        # jobs, foreground ones included, do not own the terminal, and a job that
        # touches it (ros2 bag's keyboard handler) is stopped by SIGTTOU.

OUT=${1:?usage: record.sh <output_bag_dir> [extra topics...]}
shift
ROS_SETUP=${ROS_SETUP:-/opt/ros/jazzy/setup.bash}
OLD_SETUP=${OLD_SETUP:-/workspaces/lab_ws/install/setup.bash}
NEW_SETUP=${NEW_SETUP:-$HOME/mocap_port_ws/install/setup.bash}
# Optional parameter file for the 2.0 driver (default: its pic4ser_vicon.yaml),
# e.g. NEW_PARAMS=$PWD/vicon_push.yaml for ServerPush.
NEW_PARAMS=${NEW_PARAMS:+$(realpath "$NEW_PARAMS")}
export ROS_DOMAIN_ID=${COMPARE_DOMAIN_ID:-77}
export ROS_AUTOMATIC_DISCOVERY_RANGE=${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}
LOG=$(dirname "$(realpath -m "$OUT")")/$(basename "$OUT")_logs
mkdir -p "$LOG"
[[ -e "$OUT" ]] && { echo "$OUT exists" >&2; exit 1; }

# set -u off while sourcing: ROS setup scripts read unset variables.
in_ws() { local setup=$1; shift; bash -c "set +u; source $ROS_SETUP; source $setup; exec \"\$@\"" _ "$@" </dev/null; }

# Refuse to share the domain with other nodes (e.g. drivers left over from an
# earlier run): a second publisher on a recorded topic corrupts the bag silently.
busy=$(in_ws "$NEW_SETUP" ros2 node list --no-daemon --spin-time 2 2>/dev/null || true)
if [[ -n "$busy" ]]; then
  echo "ROS domain $ROS_DOMAIN_ID is in use (left over from an earlier run?):" >&2
  echo "$busy" | sed 's/^/  /' >&2
  echo "stop those nodes, or use another domain: COMPARE_DOMAIN_ID=<id> $0 ..." >&2
  exit 1
fi

pids=()
stop() { for p in "$@"; do kill -INT -- "-$p" 2>/dev/null || true; done
         for p in "$@"; do wait "$p" 2>/dev/null || true; done; }
cleanup() {
  # Recorder first, so the bag is closed while the drivers still publish.
  stop "${pids[@]:2}"; stop "${pids[@]:0:2}"
  echo "logs: $LOG"
}
trap cleanup EXIT
trap "exit 130" INT TERM   # Ctrl-C: exit, and the EXIT trap cleans up once

echo "domain $ROS_DOMAIN_ID: starting old driver ($OLD_SETUP)"
in_ws "$OLD_SETUP" ros2 launch mocap4r2_vicon_driver mocap4r2_vicon_driver_launch.py \
  launch_rviz:=False >"$LOG/old_driver.log" 2>&1 </dev/null &
pids+=($!)
echo "domain $ROS_DOMAIN_ID: starting 2.0 driver in /v2 ($NEW_SETUP)"
in_ws "$NEW_SETUP" ros2 launch mocap4r2_vicon_driver pic4ser_vicon.launch.yaml \
  namespace:=v2 ${NEW_PARAMS:+params_file:="$NEW_PARAMS"} >"$LOG/new_driver.log" 2>&1 </dev/null &
pids+=($!)

for topic in /rigid_bodies /v2/rigid_bodies; do
  echo -n "waiting for $topic ... "
  # ros2 topic echo fails at once on a not-yet-discovered topic: retry.
  if ! in_ws "$NEW_SETUP" timeout 20 bash -c \
      "until ros2 topic echo --once $topic >/dev/null 2>&1; do sleep 0.5; done"; then
    echo "nothing after 20 s, see $LOG"; exit 1
  fi
  echo ok
done

echo "recording to $OUT (Ctrl-C to stop)"
in_ws "$NEW_SETUP" ros2 bag record -o "$OUT" --topics \
  /rigid_bodies /v2/rigid_bodies /diagnostics "$@" >"$LOG/record.log" 2>&1 </dev/null &
pids+=($!)
wait "${pids[-1]}"
