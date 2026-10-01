# SLAM and perception: how the robot finds weeds on its own map

## The pipeline

```
 joint angles ──► leg_odometry ──► odom → base_link ─┐
                                                     ├─► map → base_link  (where am I)
 lidar /scan ──► slam_toolbox ──► map → odom ────────┘         │
                         └──► /map (occupancy grid)            │
                                                               ▼
 camera ──► stem_detector ──► /stem/position (base_link) ──► stem_mission ──► /cmd_vel, /spray
              │  red hue window, flower-head centroid,          │  route, FACE, SPRAY
              │  ranged on the z = 0.29 m plane,                │
              │  camera pose read from TF (the URDF)            ▼
              └──► /stem/markers                 weed_mapper ──► /weeds/markers, /weeds/poses,
                                                  (map frame)      weed_map.yaml
```

Gazebo's ground truth (`/odom`, p3d) is **not** read by anything in that loop.
It exists only for `tools/slam_eval.py` to measure how good the estimate was.

## Run it

```bash
hexsync && cd ~/hexapod_ws
colcon build --packages-select hexapod_description hexapod_gazebo hexapod_gait \
    hexapod_vision hexapod_bringup && source install/setup.bash

ros2 launch hexapod_bringup farm.launch.py rviz:=true        # SLAM is the default
python3 ~/hexapod_ws/tools/slam_eval.py                      # 2nd terminal; Ctrl-C = report

# at the end of the run
ros2 service call /weeds/save std_srvs/srv/Trigger          # ~/.ros/weed_map.yaml
ros2 run nav2_map_server map_saver_cli -f ~/farm_map         # occupancy map

# reference run on ground truth, to separate SLAM from everything else
ros2 launch hexapod_bringup farm.launch.py localization:=truth
```

If a package is missing: `sudo apt install ros-humble-slam-toolbox
ros-humble-nav2-map-server ros-humble-tf2-ros ros-humble-visualization-msgs`.

## Parameters and run logs

- Every tuned number is in `src/hexapod_bringup/config/farm/*.yaml`, next to
  the reason for its value. `farm.launch.py` only wires nodes and frames.
  After editing: `python3 tools/check_params.py` (catches typos, which ROS 2
  silently ignores, and int/float mistakes, which kill the node), then
  hexsync and rebuild `hexapod_bringup`.
- Every mission run writes `~/.ros/mission_logs/<date>_<time>_<target>/`
  (events, weeds, path, summary with all parameters). Then
  `python3 tools/mission_report.py` for `report.md` + `report.png`, and
  `--all` for the repeatability table. Format sample:
  `docs/examples/mission_log_sample/`.

## What RViz shows (`farm.rviz`)

| Display | Meaning |
|---|---|
| Map | the occupancy grid SLAM is building from the lidar |
| LaserScan | the live scan |
| Detections (pink) | where the camera thinks each weed is, this frame |
| WeedMap | fused weeds: red = to spray, blue = treated; width = 2σ of the sightings |
| SprayJet | nozzle to weed while spraying |
| LegOdometry (green) vs GroundTruth (yellow) | believed path vs true path |
| Camera / StemDetection | raw image and the detector's annotated view |

## What changed, file by file

| File | Change |
|---|---|
| `hexapod_bringup/launch/farm.launch.py` | `localization:=slam\|truth`; leg odometry publishes `odom → base_link`; slam_toolbox uses `odom`; body_driver stops publishing TF under SLAM; mission and weed map run in `map`; `rviz:=true` |
| `hexapod_gait/body_driver.py` | `publish_tf` parameter |
| `hexapod_vision/stem_mission.py` | converts each detection with the pose **at the image timestamp** |
| `hexapod_vision/stem_detector.py` | camera pose from TF instead of copied numbers (warns if they differ); `/stem/markers` |
| `hexapod_vision/weed_mapper.py` | new: persistent weed map with treated status, RViz markers, YAML export |
| `hexapod_description/rviz/farm.rviz` | new |
| `tools/slam_eval.py` | new: trajectory error, map extent, weed-map error against truth |
| `tools/test_slam_perception.py` | new: TF tree, extrinsics, weed map, eval maths, mission on a drifting pose |

## Verified offline (no simulator)

`python3 tools/test_slam_perception.py`

- TF tree: in both modes base_link has exactly one parent, no edge has two
  publishers, and the mission's frame reaches base_link.
- The camera pose from the URDF chain and from the old parameters give the
  same rays to 1e-15 m.
- Weed map: 2 weeds from 120 noisy detections plus 8 false ones, fused to
  within 1 cm; the false ones are dropped.
- Mission on leg odometry with **no SLAM correction at all**, 3 % distance
  and 2 % turn error: both weeds still sprayed, aim within 5°, feet never
  near a plant. Detections are relative to the body, so an error in the pose
  moves the weed and the robot together.

**Not yet verified: a Gazebo run.** Run `slam_eval.py` once and put its report
on a slide; it is the evidence for the Phase 12 gate.

## What to say at the review

- The robot navigates on its **own** estimate: leg odometry from joint angles,
  corrected by lidar SLAM. Ground truth is used only to grade it.
- The weed map is georeferenced on the SLAM map, with an uncertainty per weed.
- **Limits, stated plainly:** the body is still moved kinematically by
  `body_driver` (dynamic walking is open), so leg odometry in simulation sees
  no slip. On real ground slip is what SLAM has to correct. Detection is
  colour-based; the red-flower weed is a model of spot-spraying flowering
  weeds, not species recognition.

## Next

1. IMU + leg odometry in an EKF (`robot_localization`) before SLAM.
2. Nav2 with the saved map, instead of the hand-written waypoint follower.
3. A learned detector (YOLO) and a depth camera in place of HSV + plane.
