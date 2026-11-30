# MOCAP4ROS2 

[![GitHub Action
Status](https://github.com/MOCAP4ROS2-Project/mocap/workflows/rolling/badge.svg)](https://github.com/MOCAP4ROS2-Project/mocap)
[![codecov](https://codecov.io/gh/MOCAP4ROS2-Project/mocap/rolling/graph/badge.svg)](https://codecov.io/gh/MOCAP4ROS2-Project/mocap)

This project provides support for ROS2 integration with Vicon cameras (MOCAP systems based on vision) and Technaid TechMCS IMUs (MOCAP systems based on motion sensors).

The project [MOCAP4ROS2](https://rosin-project.eu/ftp/mocap4ros2) is funded as a Focused Technical Project by [ROSIN](http://rosin-project.eu/).


<a href="http://rosin-project.eu">
  <img src="http://rosin-project.eu/wp-content/uploads/rosin_ack_logo_wide.png"
       alt="rosin_logo" height="60" >
</a>

Supported by ROSIN - ROS-Industrial Quality-Assured Robot Software Components.  
More information: <a href="http://rosin-project.eu">rosin-project.eu</a>

<img src="http://rosin-project.eu/wp-content/uploads/rosin_eu_flag.jpg"
     alt="eu_flag" height="45" align="left" >  

This project has received funding from the European Union’s Horizon 2020  
research and innovation programme under grant agreement no. 732287.

***

<p align="center"> 
<img align="center" src="https://github.com/MOCAP4ROS2-Project/mocap4ros2_exp_and_resources/blob/rolling/resources/mocap4ros_arch.png" 
    alt="mocap4ros_arch" width="100%">
</p>


***
## Description

PIC4SeR fork of [MOCAP4ROS2](https://github.com/MOCAP4ROS2-Project/mocap4r2), branch
`port-2.0`: the upstream **2.0.0** core with the PIC4SeR packages ported onto it.

| Package | Origin |
|---|---|
| `mocap4r2_control`, `mocap4r2_marker_viz`, `mocap4r2_robot_gt`, `mocap4r2_sim_driver` | upstream 2.0.0, unmodified |
| `mocap4r2_robot_localization` | PIC4SeR: `map -> odom` TF and `vicon/odom` / `vicon/odom_filtered` for a robot rigid body |
| `mocap4r2_people` | PIC4SeR: `U_*` rigid bodies as `people_msgs/People` (`vicon/people`) in the map frame |

Both PIC4SeR nodes offer `velocity_filter: ema | kalman` (constant-velocity Kalman
with innovation gating, see `params/params.yaml`).

Messages come from `mocap4r2_interfaces` 2.0.0 (`dependency_repos.repos`), which
replaces `mocap4r2_msgs`. Differences that matter for the PIC4SeR nodes:

* rigid bodies are in `rigid_bodies[]` and named by `name`; the 2.0 Vicon driver
  uses the **subject name only** (`Jackal`, not `Jackal.Jackal`);
* an occluded body arrives with `tracking_valid: false` and an identity pose:
  both nodes treat it as untracked (last valid pose re-used as before).

Upstream tools (`mocap4r2_tools`, `mocap4r2_gt_tools`, `mocap4r2_motion_tools`) are
not included; the unmodified upstream branch is tracked locally as `upstream-2.0`.

## Testing without the Vicon

`mocap4r2_sim_driver` publishes synthetic rigid bodies with noise and occlusions:

```bash
ros2 launch mocap4r2_sim_driver sim_driver.launch.yaml rviz:=false
```
