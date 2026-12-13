# Romi Project

Simulation, autonomous exploration, 2D SLAM and RGB-D dataset capture for the
Pololu **Romi** differential-drive robot, on **ROS 2 Humble + Gazebo Fortress**.

Romi drives itself around a warehouse ("Depot") world. It avoids obstacles with
a LiDAR potential field and steers toward unvisited areas. While it drives it
builds an occupancy-grid map (slam_toolbox) and records a synchronised RGB-D
dataset with camera poses. You can feed that dataset to COLMAP, Open3D, NeRF
tools, or SplaTAM (3D Gaussian Splatting).

| Folder | What it is |
|---|---|
| [`romi_ws/`](romi_ws/) | ROS 2 workspace with the `romi_gazebo` package: world + robot model, C++ wheel-encoder/PID Gazebo plugin, EKF + SLAM config, explorer, recorder. [Details](romi_ws/README.md) |
| [`ros2_docker/`](ros2_docker/) | Docker image with every dependency (ROS 2, Gazebo, bridge, SLAM, EKF) and X11 GUI forwarding. [Details](ros2_docker/README.md) |
| [`splatam_workspace/`](splatam_workspace/) | Exporter that turns a recorded session into a SplaTAM dataset, plus a SplaTAM config. [Details](splatam_workspace/README.md) |

## What it can do

- **Simulate** Romi (encoders + PID motor model, 360° LiDAR, 640×480 RGB-D camera, IMU) in the Depot world.
- **Explore autonomously**: potential-field steering, a coverage grid that biases toward unvisited areas, stuck detection and recovery, and an automatic stop at a coverage goal or timeout.
- **Map**: slam_toolbox builds `/map`. When exploration ends the map is saved (`.pgm` + `.yaml`) into the session folder.
- **Fuse sensors**: robot_localization EKF combines wheel odometry and the IMU into `/odometry/filtered`.
- **Record datasets**: RGB (JPEG), depth (16-bit PNG, mm), coloured point clouds (PLY), per-frame camera poses, a COLMAP text model, IMU/odometry/ground-truth CSVs.
- **Teleoperate**: `ros2 run romi_gazebo hold_teleop.py` (hold the arrow keys).
- **3D Gaussian Splatting**: export a session for SplaTAM (needs an NVIDIA GPU machine).

## Quick start (native Ubuntu 22.04 + ROS 2 Humble)

```bash
# 1. Dependencies (once)
sudo apt install ros-humble-ros-gz ros-humble-slam-toolbox ros-humble-robot-localization \
                 ros-humble-nav2-map-server ros-humble-joint-state-publisher python3-opencv
./ros2_docker/verify_setup.sh            # checks everything the launch file needs

# 2. Build
cd romi_ws
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash

# 3. Run (Gazebo GUI + RViz, explores until 600 coverage cells)
ros2 launch romi_gazebo romi_control.launch.py
```

### Docker instead

```bash
cd ros2_docker
xhost +local:docker
docker compose up -d --build
docker compose exec ros2_gazebo bash
# inside the container:
cd /romi_project/romi_ws && colcon build && source install/setup.bash
ros2 launch romi_gazebo romi_control.launch.py
```

Use either the native build or the container build for a given `romi_ws`, not
both. The two install trees use different absolute paths. To switch, delete
`romi_ws/build` and `romi_ws/install` first.

### Launch arguments

| Argument | Default | Meaning |
|---|---|---|
| `explore` | `true` | run the autonomous explorer (`false` = drive with teleop) |
| `coverage_stop_cells` | `600` | stop after this many 0.5 m cells have been visited |
| `exploration_timeout` | `0.0` | stop after N **sim** seconds (0 = off) |
| `record` | `true` | run the dataset recorder |
| `output_root` | *(workspace)/data* | where `romi_capture_*` sessions are written (or set `ROMI_DATA_DIR`) |
| `gui` | `true` | `false` = headless Gazebo server |
| `rviz` | `true` | start RViz |
| `shutdown_on_finish` | `false` | stop the whole launch once exploration ends and the map is saved |

Example: a fully headless, 5-minute capture that closes itself:

```bash
ros2 launch romi_gazebo romi_control.launch.py gui:=false rviz:=false \
    exploration_timeout:=300 shutdown_on_finish:=true
```

Manual driving: `explore:=false`, then in another terminal
`ros2 run romi_gazebo hold_teleop.py`.

## Output

Each run creates `romi_ws/data/romi_capture_YYYYMMDD_HHMMSS/` containing:
`images/rgb`, `images/depth`, `pointclouds/`, `frames.csv`, `camera_info.json`,
`cameras.txt` + `images.txt` (COLMAP), `odometry*.csv`, `imu.csv`,
`ground_truth.csv`, `transforms.csv`, and `romi_map_*.pgm/.yaml`.
The format is described in [romi_ws/README.md](romi_ws/README.md#outputs--dataset-format).
A 2-minute run produces about 400 frames and about 1.4 GB, mostly PLY files.
Set the recorder parameter `save_pointclouds:=false` if you only need images.

## Troubleshooting

| Symptom | Cause / fix |
|---|---|
| `Package 'ros_gz_bridge' not found` | `sudo apt install ros-humble-ros-gz-bridge` (or `ros-humble-ros-gz`) |
| Robot doesn't move, nothing in RViz | Check that the bridge is running: `ros2 topic hz /lidar/scan` |
| Strange jumps / duplicated topics after a previous run | A Gazebo server from an earlier run is still alive: `pkill -f "ign gazebo"` (the launch file now terminates its own server on shutdown) |
| Depot world loads slowly the first time | Gazebo downloads the Depot model from Fuel once and caches it under `~/.ignition/fuel` |
| Two machines don't see each other's topics | Use the same `ROS_DOMAIN_ID` (the container uses 42) and `ROS_LOCALHOST_ONLY=0` |
