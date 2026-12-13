# Romi Autonomous Exploration & Mapping Pipeline

This workspace contains a production-ready ROS 2 (Humble) + Gazebo Ignition (Fortress) environment for the Romi differential drive robot. It leverages a fully autonomous exploration architecture based on reactive potential-field steering, coverage-based novelty guidance, a robust 2D SLAM pipeline, and a comprehensive 3D dataset recording system for structure-from-motion (SfM) pipelines.

##  Architecture Overview

The system is designed in a modular, distributed architecture across several ROS 2 nodes, communicating via DDS:

1. **Simulation Engine (`ros_gz_sim`)**: Gazebo Ignition Fortress simulates the environment (`tugbot_depot.sdf`), handling physics, collision intersections, and rendering.
2. **Robot Model (`romi_meshes.urdf`)**: A customized URDF representing Romi. The chassis dimensions are explicitly defined (0.16m width) to allow physics-aware navigation. 
3. **Sensor Plugins**:
   - **Custom Differential Drive C++ Plugin** (`romi_encoder_plugin.cpp`): Simulates wheel encoders + PID motor dynamics and publishes odometry (`/model/romi/odometry`). The SDF parameter `<odom_source>` selects the pose source: `ground_truth` (default, exact Gazebo pose, no drift) or `encoders` (dead reckoning from wheel speeds with realistic drift, starting at 0,0).
   - **2D GPU LiDAR**: 360° scan array.
   - **RealSense RGB-D Camera**: Point clouds (`/depth_camera/points`), RGB images (`/depth_camera/image`), and Depth Maps (`/depth_camera/depth_image`).
   - **IMU**: High-frequency acceleration and angular velocity data.
4. **State Estimation (`robot_localization`)**: An Extended Kalman Filter (EKF) fuses raw wheel odometry with IMU data to produce a highly stable, drift-compensated transform (`/odometry/filtered`).
5. **Autonomy Engine (`autonomous_explorer.py`)**: The brain of the operation. Consumes LiDAR and Odometry to generate `/cmd_vel` vectors using a Hybrid Potential-Field algorithm.
6. **Data Recorder (`data_recorder.py`)**: A synchronous, non-blocking node that captures synchronized sensor outputs to disk, formatting them specifically for downstream 3D reconstruction (e.g., COLMAP, NeRF).
7. **Mapping (`slam_toolbox`)**: Asynchronous 2D SLAM node that builds an occupancy grid (`/map`) of the environment using the filtered odometry and LiDAR scans.

---

## System Schema & Data Flow

```text
[Gazebo Simulation]
       │
       ├─> (Raw Odom) ─────> [ EKF Node ] ─────> (Filtered Odom) ────┬────> [ autonomous_explorer.py ]
       ├─> (IMU) ──────────> (robot_localization)                    │                  │
       ├─> (2D LiDAR) ───────────────────────────────────────────────┤                  V
       │                                                             │             (Twist Cmd)
       ├─> (RGB Image) ────┐                                         │                  │
       ├─> (Depth Image) ──┼─────────────────────────────────────────┼──────> [ Gazebo /cmd_vel ]
       ├─> (Point Cloud) ──┘                                         │
       │                                                             │
       └─> [ data_recorder.py ] <────────────────────────────────────┘
                  │
                  V
     [ SSD Storage: data/romi_capture_YYYYMMDD_HHMMSS/ ]
```

---

## Algorithms & Autonomy Working Principles

The exploration engine relies on a fusion of classical robotics state estimation and a custom **Hybrid Potential Field + State Machine** architecture for navigation. 

### 1. Extended Kalman Filter (EKF)
Used for State Estimation via the `robot_localization` package. 
- Wheel encoders alone suffer from drift (slip over time). 
- The EKF algorithm mathematically fuses the raw wheel odometry with the high-frequency angular velocity from the IMU to output a highly stable, drift-compensated pose (`/odometry/filtered`).

### 2. 2D SLAM (Simultaneous Localization and Mapping)
Provided by the `slam_toolbox` package.
- It takes the EKF-filtered odometry and the 2D LiDAR scans and uses them to asynchronously build an occupancy grid (`/map`) of the environment while simultaneously tracking the robot's location within that emerging map.

### 3. Hybrid Potential-Field Steering (Reactive Navigation)
This is the primary algorithm driving the robot. Instead of plotting a rigid path, it uses the 2D LiDAR to create a "force field" around the robot:
- **Repulsive Forces**: The LiDAR field is divided into 7 sectors. Obstacles within an influence radius (`obstacle_threshold`) exert a repulsive force inversely proportional to distance ($\propto 1/d$).
- **Curvature Control**: These forces are summed together to create continuous, smooth steering vectors, allowing the robot to naturally "curve" around corners and obstacles without having to stop to turn.
- **Velocity Profiling**: Linear velocity is directly proportional to forward clearance. The robot sprints in open areas and crawls through narrow gaps.

### 4. Coverage Grid & Novelty-Biased Exploration
To ensure the robot doesn't just drive in circles in a safe area, we built a custom exploration algorithm based on **Spatial Hashing** and **Frontier Exploration**:
- **Discretization**: The world is divided into a spatial hash map of 0.5m grid cells. As the robot traverses, cells are marked as `visited`.
- **Lookahead Bias (Novelty Score)**: The robot projects a 4.0m ray into the left and right diagonal quadrants. It counts the number of *unvisited* cells along each ray. 
- **Attractive Force**: This novelty score is converted into an attractive force that applies a continuous rotational bias to the potential field, gently steering the robot toward unexplored territory without requiring hard state changes.

### 5. Kinematic Displacement Watchdog
A deterministic safety algorithm we wrote to detect "stuck" states:
- It tracks the robot's Cartesian displacement ($d = \sqrt{(x_2 - x_1)^2 + (y_2 - y_1)^2}$) over a rolling 5-second window. 
- If the robot moves less than 0.08m despite the motors being active, the algorithm concludes the robot is trapped and overrides the potential field with a decisive `SPINNING` or `REVERSING` escape sequence.

### 6. Kinematic Dimension & Gap-Width Checks
Romi is physically aware of its own dimensions:
- **Chassis Width**: 0.16m
- **Minimum Safe Passage**: Computed dynamically as chassis width plus a clearance margin (`MIN_PASSAGE = 0.30m`). 
The robot continuously sums the left and right lateral distances. If the total passage width is less than `0.30m`, the robot refuses entry, drastically reducing lateral collisions with thin poles and table legs.

---

## Challenges Faced & Solved

1. **The LiDAR "Blind Spot" Bug (Min Range Satiation)**
   - **Challenge:** The robot kept ramming into thin vertical poles. Logs showed the robot believed the path was `inf` (completely clear).
   - **Cause:** The LiDAR hardware configuration had a `min_range` of `0.12m`. When Romi's physical bumper (which extends `0.08m`) touched a pole, the pole was `0.08m` from the LiDAR sensor. Because `0.08m < 0.12m`, the LiDAR reported values below `min_range`. The code filtered these out as "invalid", resulting in an empty array, which mathematically resolved to `infinity` (clear path).
   - **Solution:** Modified the `_zone()` function. If even a *single ray* in a sector registers a value less than or equal to `scan.range_min`, the code overrides the distance to `0.05m` (contact distance), instantly triggering a violent REVERSING maneuver.

2. **Force-Cancellation Stalling**
   - **Challenge:** In perfect corners, the repulsive force from the front wall and side wall mathematically canceled out to a `0.0` steering vector, causing the robot to drive straight into the corner and get stuck.
   - **Solution:** Implemented a **Force Cancellation Deadzone**. If forward clearance is low but the net steering vector is near zero, the algorithm injects a synthetic `0.8 rad/s` rotation based on whichever side has slightly more clearance, forcing the robot out of equilibrium.

3. **Data Overwriting & File Desynchronization**
   - **Challenge:** Restarting the node via `Ctrl+C` caused the data recorder to overwrite the previous session's directory, destroying hours of 3D reconstruction data.
   - **Solution:** Rewrote `data_recorder.py` to use absolute workspace resolution and timestamped directories (`romi_capture_YYYYMMDD_HHMMSS`). A safety `while candidate.exists():` loop guarantees an index suffix (`_1`, `_2`) is appended if two sessions start in the exact same second.

---

## System Paths

- **Core Launch File:** `src/romi_gazebo/launch/romi_control.launch.py`
- **Gazebo World Definition:** `src/romi_gazebo/models/tugbot_depot.sdf`
- **Autonomy Engine:** `src/romi_gazebo/scripts/autonomous_explorer.py`
- **Data Pipeline:** `src/romi_gazebo/scripts/data_recorder.py`
- **EKF Configuration:** `src/romi_gazebo/config/ekf_params.yaml`
- **URDF / Robot Model (RViz):** `src/romi_gazebo/models/romi_meshes.urdf`
- **SLAM Configuration:** `src/romi_gazebo/config/slam_params.yaml`

---

## Outputs & Dataset Format

All data is recorded into a session-specific folder under `<workspace>/data/`
(override with the `output_root` launch argument or the `ROMI_DATA_DIR` environment variable).
The recorder publishes the folder path on `/data_recorder/session_dir`, and the explorer saves the SLAM map there when it finishes.

**Example Output Path:**
`~/Documents/robotics/romi_project/romi_ws/data/romi_capture_20260608_185435/`

A *frame* is saved for every 3rd point cloud (`cloud_every_n`, ~3.3 Hz). Frame assembly waits up to `frame_wait` (1 s) until the RGB image, the depth image and the TF for that exact timestamp have arrived, so every frame is time-consistent.

### Output Placeholder Schema

```text
romi_capture_YYYYMMDD_HHMMSS/
├── frames.csv               # per frame: stamps, camera pose in odom (camera body axes), exact-pose flag, #points
├── camera_info.json         # intrinsics (fx, fy, cx, cy, distortion); fx = fy ≈ 554.4 for the 60° 640×480 camera
├── cameras.txt              # COLMAP camera (PINHOLE)
├── images.txt               # COLMAP poses: world→camera, OpenCV optical axes (ID QW QX QY QZ TX TY TZ 1 NAME)
├── points3D.txt             # empty (COLMAP "known poses" model)
├── romi_map_*.pgm / .yaml   # SLAM occupancy grid saved when exploration ends
├── ground_truth.csv         # Raw Gazebo World coordinates (X, Y, Z, QX, QY, QZ, QW)
├── imu.csv                  # 100Hz acceleration and gyroscope vectors
├── odometry.csv             # EKF-Filtered odometry
├── odometry_raw.csv         # Direct wheel-encoder odometry (for drift analysis)
├── trajectory.csv           # Cleaned X,Y,Z,Q path history
├── transforms.csv           # camera→odom, odom→base_link, map→odom at each frame stamp
├── images/
│   ├── rgb/                 # Synchronized 8-bit JPEG RGB frames
│   │   ├── frame_000000.jpg
│   │   └── frame_000001.jpg
│   └── depth/               # Synchronized 16-bit PNG Depth maps (in millimetres)
│       ├── frame_000000.png
│       └── frame_000001.png
└── pointclouds/             # Binary little-endian PLY (XYZ + RGB) in the camera body frame (x fwd, y left, z up)
    ├── cloud_000000.ply
    └── cloud_000001.ply
```

*(Note: Point clouds are saved in binary little-endian format to reduce disk I/O latency, making them 5x smaller and 10x faster to write than ASCII PLYs. Depth maps are converted from Gazebo 32FC1 floats to 16UC1 millimetres, complying with standard Open3D and BundleFusion pipelines).*

## Issues Found & Fixed (Dec 2026 review)

Each of these was reproduced in a headless end-to-end run (`gui:=false rviz:=false`) and verified fixed.

| # | Problem | Effect | Fix |
|---|---|---|---|
| 1 | IMU `<topic>` sat inside a nested `<plugin>` instead of `<sensor>` | IMU published on a long auto-generated topic; nothing on `/imu`, `imu.csv` empty | `<topic>imu</topic>` moved into `<sensor>` |
| 2 | EKF config used `odometry0_*` (robot_localization expects `odom0_*`) | Together with #1 the EKF had **no inputs**: `/odometry/filtered` never published, the explorer always believed it was at (0,0), so it spun every 5 s ("Pose-stuck") and the coverage goal could never be reached | renamed to `odom0_*` |
| 3 | EKF Mahalanobis rejection thresholds with zero-covariance Gazebo data; no lag smoothing | odometry rejected/dropped as "outliers" or "older than last update" | thresholds removed, `smooth_lagged_data: true` |
| 4 | odom→base_link TF stamped with `now()+1 ms` (lagging `/clock`) and recorder TF lookups blocking the only executor thread | ~3,600 "extrapolation into the future" failures; most frames had no pose | TF stamped with the odometry message time; non-blocking deferred frame assembly |
| 5 | RGB/depth paired with clouds as "latest received" | ~75 % of frames had no RGB or a mismatched one | timestamp-matched pairing (≤ 60 ms) |
| 6 | `images.txt` held camera→world poses in ROS body axes | not valid COLMAP extrinsics | world→camera, OpenCV optical axes, plus `cameras.txt` |
| 7 | Per-point Python PLY/PointCloud2 loop | seconds per cloud; executor starved | vectorised NumPy (~20 ms per 307k-point cloud) |
| 8 | Data written to `install/data` with a normal `colcon build` | a clean rebuild deleted all datasets | sessions go to `<workspace>/data` |
| 9 | IMU frame `romi/imu_link/imu_sensor` missing from TF; `imu_link` had two parents | robot_localization could not use the IMU | static TF for the real IMU frame |
| 10 | Odometry had no `child_frame_id` | EKF could not use the twist | plugin sets `child_frame_id: base_link` |
| 11 | Explorer used wall-clock time, blocked 1 s waiting for a service, double-decremented its recovery timer, saved the map to `/tmp` | wrong timeouts when RTF ≠ 1, stalls, short recoveries | sim-clock timers, non-blocking client, map saved in the session folder |
| 12 | `ign gazebo` server survived Ctrl+C | orphan simulators mixed their topics into the next run | launch terminates its own server on shutdown |
| 13 | URDF wheels on the wrong sides vs. the SDF | mirrored wheels in RViz | URDF matches the SDF |
| 14 | SplaTAM "live bridge" imported a non-existent `splatam.slam.SplatAM` API; intrinsics hard-coded wrong (fx 381.3) | could not run | replaced by a working exporter to SplaTAM's `nerfcapture` format |

## Known Limitations

- **Odometry is ground truth by default** (`<odom_source>ground_truth</odom_source>` in the world SDF), so the EKF and SLAM have no drift to correct. Set it to `encoders` for a realistic drift / sensor-fusion study.
- `ground_truth.csv` comes from `/world/.../dynamic_pose/info` (a `PoseArray` without names). The robot is identified as the entity nearest the spawn pose (1, 1) in the first message.
- `scan_frame_remapper.py` is now a no-op: `ros_gz_bridge` already converts `romi::sensor_mount::lidar` to `romi/sensor_mount/lidar`. It is kept for compatibility.
- The explorer is purely reactive (no global planner), so coverage of a large warehouse is slow. A frontier planner on top of `/map` (e.g. Nav2) would explore far faster.

![alt text](image.jpeg)
