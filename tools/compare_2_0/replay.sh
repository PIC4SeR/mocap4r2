#!/usr/bin/env bash
# Replay a record.sh bag through each pipeline's estimators, one at a time:
#   old: /rigid_bodies    -> lab_ws mocap4r2_robot_localization + mocap4r2_people
#   new: /v2/rigid_bodies -> port-2.0 mocap4r2_robot_localization + mocap4r2_people
# Both runs use params.yaml (same filter settings) and simulated time from the
# bag, and record /vicon/odom, /vicon/odom_filtered, /vicon/people to
# <out_dir>/old and <out_dir>/new.
#
# The robot's own TF is not needed: base_link -> base_mocap_link and
# odom -> base_link are published as static transforms (BODY_TO_ROBOT, default
# identity: "x y z yaw pitch roll" of base_mocap_link in base_link), so
# vicon/odom is the rigid-body pose; map -> odom is not compared.
#
# Usage: replay.sh <record_bag> <out_dir>
set -euo pipefail
set -m  # job control: each background job gets its own process group, so
        # "kill -INT -- -PGID" reaches the program behind the in_ws wrapper.
        # Every command reads stdin from /dev/null (in_ws): under set -m a script's
        # jobs, foreground ones included, do not own the terminal, and a job that
        # touches it (ros2 bag's keyboard handler) is stopped by SIGTTOU.

BAG=$(realpath "${1:?usage: replay.sh <record_bag> <out_dir>}")
OUT=${2:?usage: replay.sh <record_bag> <out_dir>}
HERE=$(dirname "$(realpath "$0")")
PARAMS=${PARAMS:-$HERE/params.yaml}
ROS_SETUP=${ROS_SETUP:-/opt/ros/jazzy/setup.bash}
OLD_SETUP=${OLD_SETUP:-/workspaces/lab_ws/install/setup.bash}
NEW_SETUP=${NEW_SETUP:-$HOME/mocap_port_ws/install/setup.bash}
OLD_BODY=${OLD_BODY:-Jackal.Jackal}
NEW_BODY=${NEW_BODY:-Jackal}
read -r -a B2R <<<"${BODY_TO_ROBOT:-0 0 0 0 0 0}"
export ROS_DOMAIN_ID=${REPLAY_DOMAIN_ID:-78}
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
mkdir -p "$OUT"
for v in ${VERSIONS:-old new}; do [[ -e "$OUT/$v" ]] && { echo "$OUT/$v exists" >&2; exit 1; }; done

stop() { for p in "$@"; do kill -INT -- "-$p" 2>/dev/null || true; done
         for p in "$@"; do wait "$p" 2>/dev/null || true; done; }
in_ws() { local setup=$1; shift; bash -c "set +u; source $ROS_SETUP; source $setup; exec \"\$@\"" _ "$@" </dev/null; }

# Job groups still running: stopped on any exit, Ctrl-C included. (Without
# this, an interrupted replay left its estimators subscribed on the domain and
# the next replay processed every frame twice.)
live=()
trap '[[ ${#live[@]} -gt 0 ]] && stop "${live[@]}"' EXIT
trap 'exit 130' INT TERM

# Refuse to share the domain with other nodes: they would add to (or take
# from) the replayed topics without any error.
busy=$(in_ws "$NEW_SETUP" ros2 node list --no-daemon --spin-time 2 2>/dev/null || true)
if [[ -n "$busy" ]]; then
  echo "ROS domain $ROS_DOMAIN_ID is in use (left over from an earlier run?):" >&2
  echo "$busy" | sed 's/^/  /' >&2
  echo "stop those nodes, or use another domain: REPLAY_DOMAIN_ID=<id> $0 ..." >&2
  exit 1
fi

run() {  # run <old|new> <setup> <stream topic> <rigid_body_name>
  local v=$1 setup=$2 topic=$3 body=$4 pids=()
  echo "== $v: $topic -> estimators ($setup)"
  in_ws "$setup" ros2 run tf2_ros static_transform_publisher \
    --x "${B2R[0]}" --y "${B2R[1]}" --z "${B2R[2]}" \
    --yaw "${B2R[3]}" --pitch "${B2R[4]}" --roll "${B2R[5]}" \
    --frame-id base_link --child-frame-id base_mocap_link \
    --ros-args -r __node:=body_tf >/dev/null 2>&1 </dev/null &
  pids+=($!)
  in_ws "$setup" ros2 run tf2_ros static_transform_publisher \
    --frame-id odom --child-frame-id base_link --ros-args -r __node:=odom_tf >/dev/null 2>&1 </dev/null &
  pids+=($!)
  in_ws "$setup" ros2 run mocap4r2_robot_localization localization_program --ros-args \
    --params-file "$PARAMS" -p use_sim_time:=true -p "rigid_body_name:=$body" \
    >"$OUT/${v}_localization.log" 2>&1 </dev/null &
  pids+=($!)
  in_ws "$setup" ros2 run mocap4r2_people people_program --ros-args \
    --params-file "$PARAMS" -p use_sim_time:=true >"$OUT/${v}_people.log" 2>&1 </dev/null &
  pids+=($!)
  in_ws "$NEW_SETUP" ros2 bag record --use-sim-time -o "$OUT/$v" --topics \
    /vicon/odom /vicon/odom_filtered /vicon/people >"$OUT/${v}_record.log" 2>&1 </dev/null &
  local rec=$!
  live=("$rec" "${pids[@]}")
  in_ws "$NEW_SETUP" timeout 20 bash -c \
    'until ros2 node list 2>/dev/null | grep -q mocap4r2_people; do sleep 0.2; done' \
    || { echo "estimators did not start, see $OUT/${v}_*.log"; exit 1; }
  sleep 2  # discovery between the player and the subscribers
  local remap=()
  [[ "$topic" != /rigid_bodies ]] && remap=(--remap "$topic:=/rigid_bodies")
  in_ws "$NEW_SETUP" ros2 bag play "$BAG" --clock 200 --topics "$topic" "${remap[@]}" \
    >"$OUT/${v}_play.log" 2>&1
  sleep 1
  stop "$rec"
  stop "${pids[@]}"
  live=()
}

# VERSIONS="new" with NEW_TOPIC=/rigid_bodies replays a single 2.0 recording
# (e.g. the driver running on the Vicon PC) without an old stream.
NEW_TOPIC=${NEW_TOPIC:-/v2/rigid_bodies}
for v in ${VERSIONS:-old new}; do
  case $v in
    old) run old "$OLD_SETUP" /rigid_bodies "$OLD_BODY" ;;
    new) run new "$NEW_SETUP" "$NEW_TOPIC" "$NEW_BODY" ;;
    *) echo "unknown version $v" >&2; exit 1 ;;
  esac
done
echo "done: $OUT"
