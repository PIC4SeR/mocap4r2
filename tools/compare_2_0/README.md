# Pre-2.0 vs 2.0 pipeline comparison

Runs the old (`rolling`: old Vicon driver + `mocap4r2_msgs` + fork nodes) and
the new (`port-2.0`) pipelines on the **same Vicon frames** and reports the
differences.

| Step | Script | Needs |
|---|---|---|
| 1. record both drivers at once | `record.sh <bag>` | the Vicon (two DataStream clients) |
| 2. replay each stream into its own estimators | `replay.sh <bag> <out>` | nothing live |
| 3. report | `analyze.py <bag> <out>` | nothing live |

`OLD_SETUP` (default `/workspaces/lab_ws/install/setup.bash`) and `NEW_SETUP`
(default `~/mocap_port_ws/install/setup.bash`) select the two builds. Build
`lab_ws`'s mocap packages from `rolling` first, so "old" is what you run today.

## 1. Record

```bash
./record.sh ~/bags/compare_01            # Ctrl-C to stop
```

Starts the old driver (`/rigid_bodies`) and the 2.0 driver in `/v2`
(`/v2/rigid_bodies`, `/diagnostics`) on an isolated ROS domain (77, localhost),
so it can run next to an experiment without adding a second `/rigid_bodies`
publisher to it. Only the Vicon is needed: the robot does not have to run ROS.

A useful recording (a few minutes):
- the Jackal **standing still** for 30 s (velocity noise floor);
- driven or pushed around: straight runs and turns in place (velocity agreement);
- a few **occlusions** (cover the markers, walk in front of the cameras);
- people (`U_*` subjects) standing and walking.

### 2.0 driver in ServerPush mode

The 2.0 driver pulls frames by default (`stream_mode: ClientPullPreFetch`): one
frame per network round trip, so over the VPN it skips frames (about 10% in
`compare_02`, twice the old driver's). To record the 2.0 driver streaming every
frame instead:

```bash
NEW_PARAMS=$PWD/vicon_push.yaml ./record.sh ~/bags/compare_03
```

The old driver runs in the same session as the common reference, so compare
the "2.0 vs old" rows of this recording with those of a pull recording.

## 2. Replay

```bash
./replay.sh ~/bags/compare_01 ~/bags/compare_01_replay
```

Plays each stream, in turn and in simulated time, into
`mocap4r2_robot_localization` + `mocap4r2_people` from the matching build, with
the **same filter parameters** (`params.yaml`, from real_test's vicon profile).
`OLD_BODY` / `NEW_BODY` set the robot body names (`Jackal.Jackal` / `Jackal`).
`base_mocap_link` is placed at `base_link` (`BODY_TO_ROBOT` to change it), so
`vicon/odom` is the rigid-body motion; `map -> odom` is not compared.

## 3. Analyze

```bash
python3 analyze.py ~/bags/compare_01 ~/bags/compare_01_replay
```

Frames are matched between the two streams by the robot pose (identical for
the same Vicon frame; the old driver's `frame_number` is its own counter).
Writes `report.md` and plots to the replay directory:

- **drivers**: stamp offset (2.0 - old; should be the Vicon latency), stamp
  jitter against the Vicon frame clock, repeated frames, dropped frames,
  untracked frames;
- **estimators**: velocity noise while stationary, roughness (RMS second
  difference), old vs 2.0 velocity on the same frame, position jumps, holds
  during occlusions, poses at the mocap origin; per person.

## Self-test (no Vicon)

```bash
./test/selftest.sh /tmp/compare_selftest
```

The 2.0 sim driver stands in for the 2.0 Vicon driver and
`test/old_driver_emulator.py` for the old one (stamp at publish time, all-zero
pose when occluded, 2% repeated frames). The report must show a stamp offset of
about -4 ms (the simulated latency), about 2% repeated frames in the old stream
only and about 1% dropped frames.
