# Romi → SplaTAM (3D Gaussian Splatting)

[SplaTAM](https://github.com/spla-tam/SplaTAM) builds a 3D Gaussian Splatting
map from RGB-D frames. It has no ROS interface. It runs on datasets through
`python scripts/splatam.py <config>`. This folder converts a Romi recording
into one of the dataset formats SplaTAM loads (`nerfcapture`).

```
Laptop (Gazebo)                                   GPU PC (NVIDIA + CUDA)
ros2 launch romi_gazebo romi_control.launch.py
  → romi_ws/data/romi_capture_<date>/      ──copy──►  export_splatam.py → SplaTAM
```

| File | Purpose |
|---|---|
| `export_splatam.py` | Session → `<out>/<scene>/{transforms.json, rgb/N.png, depth/N.png}`. Needs only `numpy` + `opencv-python`. |
| `configs/romi/splatam.py` | SplaTAM config. It reuses SplaTAM's own iPhone config and overrides the dataset path, the 640×480 resolution and the frame count. |

## 1. Record a session (laptop)

```bash
cd ~/Documents/robotics/romi_project/romi_ws && source install/setup.bash
ros2 launch romi_gazebo romi_control.launch.py exploration_timeout:=180 shutdown_on_finish:=true
```

The session lands in `romi_ws/data/romi_capture_YYYYMMDD_HHMMSS/`.

## 2. Export (any machine)

```bash
python3 splatam_workspace/export_splatam.py romi_ws/data/romi_capture_YYYYMMDD_HHMMSS \
        --out ~/SplaTAM/data/Romi --scene romi --stride 2
```

- `--stride 2` keeps every 2nd frame (~1.6 Hz). Use `--max-frames N` for a quick test.
- Depth is rescaled from millimetres to SplaTAM's `nerfcapture` scale (value = metres × 6553.5).
- Poses are written camera-to-world in the OpenGL convention that this loader expects.
- Sessions recorded before the Dec 2026 recorder fixes have no `frames.csv`. The exporter then falls back to the old `images.txt`, but those sessions are missing many RGB frames and poses.

## 3. Install SplaTAM (GPU PC, once)

Follow the [SplaTAM README](https://github.com/spla-tam/SplaTAM#installation)
(Python 3.10, PyTorch + CUDA, `pip install -r requirements.txt`). Then:

```bash
mkdir -p ~/SplaTAM/configs/romi
cp splatam_workspace/configs/romi/splatam.py ~/SplaTAM/configs/romi/
```

## 4. Run

```bash
cd ~/SplaTAM
conda activate splatam
export ROMI_DATA=$HOME/SplaTAM/data/Romi ROMI_SCENE=romi
python scripts/splatam.py configs/romi/splatam.py           # tracking + mapping
python viz_scripts/final_recon.py configs/romi/splatam.py   # interactive viewer
python scripts/export_ply.py configs/romi/splatam.py        # Gaussians → PLY
```

Results go to `~/SplaTAM/experiments/Romi/<scene>/`.

## Notes

- **No GPU on the laptop?** Only step 4 needs CUDA. Recording and exporting run anywhere.
- **Live (online) splatting** would require porting SplaTAM's `scripts/iphone_demo.py` loop to read ROS topics instead of its CycloneDDS iPhone stream. That is not implemented here. The earlier `splatam_live_viewer.py` called a `splatam.slam.SplatAM` class that does not exist in SplaTAM, so it was removed.
- Camera intrinsics come from the recorded `camera_info.json` (fx = fy ≈ 554.4, cx = 320, cy = 240 for the simulated 60° 640×480 camera).
