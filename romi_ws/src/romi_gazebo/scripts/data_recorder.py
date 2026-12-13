#!/usr/bin/env python3
"""
data_recorder.py  — 3D reconstruction dataset recorder for Romi
────────────────────────────────────────────────────────────────
Session folder: <output_root>/romi_capture_YYYYMMDD_HHMMSS/

  images/rgb/frame_XXXXXX.jpg     RGB frame matched to the cloud by timestamp
  images/depth/frame_XXXXXX.png   16-bit depth in millimetres (0 = invalid)
  pointclouds/cloud_XXXXXX.ply    binary PLY, XYZ(+RGB), camera body frame
                                  (x forward, y left, z up)
  frames.csv                      one row per saved frame: stamps + camera
                                  pose (camera body frame in pose_frame)
  camera_info.json                intrinsics
  cameras.txt / images.txt        COLMAP text model (PINHOLE, world→camera,
                                  OpenCV optical axes) — usable as known poses
  odometry.csv / odometry_raw.csv EKF output / plugin odometry
  imu.csv, ground_truth.csv, trajectory.csv, transforms.csv

The session folder path is published (latched) on /data_recorder/session_dir
so other nodes (e.g. the explorer's map saver) can write into it.
"""

import csv
import json
import os
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, Imu, PointCloud2, PointField
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseArray
from std_msgs.msg import String
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformListener, TransformException

try:
    import cv2
except ImportError:  # pragma: no cover - cv2 is a declared dependency
    cv2 = None


# ── geometry helpers ─────────────────────────────────────────────

def quat_to_rot(qx, qy, qz, qw):
    n = qx * qx + qy * qy + qz * qz + qw * qw
    if n < 1e-12:
        return np.eye(3)
    s = 2.0 / n
    return np.array([
        [1 - s * (qy * qy + qz * qz), s * (qx * qy - qz * qw), s * (qx * qz + qy * qw)],
        [s * (qx * qy + qz * qw), 1 - s * (qx * qx + qz * qz), s * (qy * qz - qx * qw)],
        [s * (qx * qz - qy * qw), s * (qy * qz + qx * qw), 1 - s * (qx * qx + qy * qy)],
    ])


def rot_to_quat(R):
    """Return (qw, qx, qy, qz) with qw >= 0."""
    t = np.trace(R)
    if t > 0:
        s = np.sqrt(t + 1.0) * 2
        qw, qx = 0.25 * s, (R[2, 1] - R[1, 2]) / s
        qy, qz = (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        qw, qx = (R[2, 1] - R[1, 2]) / s, 0.25 * s
        qy, qz = (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        qw, qx = (R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s
        qy, qz = 0.25 * s, (R[1, 2] + R[2, 1]) / s
    else:
        s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        qw, qx = (R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s
        qy, qz = (R[1, 2] + R[2, 1]) / s, 0.25 * s
    q = np.array([qw, qx, qy, qz])
    return tuple(-q if qw < 0 else q)


# Rotation taking OpenCV optical axes (x right, y down, z forward) to the
# Gazebo/ROS camera body axes (x forward, y left, z up).
R_BODY_OPTICAL = np.array([[0.0, 0.0, 1.0],
                           [-1.0, 0.0, 0.0],
                           [0.0, -1.0, 0.0]])


def colmap_world_to_camera(t_wc_body, q_wc_body):
    """Camera body pose in world  →  COLMAP (qw,qx,qy,qz,tx,ty,tz), world→camera,
    OpenCV optical convention."""
    R_wb = quat_to_rot(*q_wc_body)
    R_wc = R_wb @ R_BODY_OPTICAL          # optical camera → world
    R_cw = R_wc.T
    t_cw = -R_cw @ np.asarray(t_wc_body)
    qw, qx, qy, qz = rot_to_quat(R_cw)
    return qw, qx, qy, qz, t_cw[0], t_cw[1], t_cw[2]


# ── point cloud helpers ──────────────────────────────────────────

_PF_DTYPES = {
    PointField.INT8: 'i1', PointField.UINT8: 'u1',
    PointField.INT16: 'i2', PointField.UINT16: 'u2',
    PointField.INT32: 'i4', PointField.UINT32: 'u4',
    PointField.FLOAT32: 'f4', PointField.FLOAT64: 'f8',
}


def cloud_to_numpy(msg: PointCloud2):
    """Vectorised PointCloud2 → (N×3 float32 xyz, N×3 uint8 rgb or None)."""
    fields = {f.name: f for f in msg.fields}
    endian = '>' if msg.is_bigendian else '<'
    names, formats, offsets = [], [], []
    for name in ('x', 'y', 'z', 'rgb', 'rgba'):
        f = fields.get(name)
        if f is not None and f.datatype in _PF_DTYPES:
            names.append(name)
            formats.append(endian + _PF_DTYPES[f.datatype])
            offsets.append(f.offset)
    dtype = np.dtype({'names': names, 'formats': formats,
                      'offsets': offsets, 'itemsize': msg.point_step})

    raw = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    rows = raw.reshape(msg.height, msg.row_step)[:, :msg.width * msg.point_step]
    arr = np.ascontiguousarray(rows).view(dtype).reshape(-1)

    xyz = np.stack([arr['x'], arr['y'], arr['z']], axis=1).astype(np.float32)
    valid = np.isfinite(xyz).all(axis=1)
    xyz = xyz[valid]

    rgb = None
    cname = 'rgb' if 'rgb' in names else ('rgba' if 'rgba' in names else None)
    if cname is not None:
        packed = np.ascontiguousarray(arr[cname][valid]).view(np.uint32)
        rgb = np.stack([(packed >> 16) & 0xFF, (packed >> 8) & 0xFF,
                        packed & 0xFF], axis=1).astype(np.uint8)
    return xyz, rgb


def write_ply_binary(path: Path, xyz: np.ndarray, rgb: np.ndarray = None):
    """Binary little-endian PLY written in one call."""
    has_color = rgb is not None and len(rgb) == len(xyz)
    header = ['ply', 'format binary_little_endian 1.0',
              f'element vertex {len(xyz)}',
              'property float x', 'property float y', 'property float z']
    if has_color:
        header += ['property uchar red', 'property uchar green', 'property uchar blue']
        dt = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'),
                       ('r', 'u1'), ('g', 'u1'), ('b', 'u1')])
    else:
        dt = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4')])
    header.append('end_header')
    data = np.empty(len(xyz), dtype=dt)
    data['x'], data['y'], data['z'] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    if has_color:
        data['r'], data['g'], data['b'] = rgb[:, 0], rgb[:, 1], rgb[:, 2]
    with path.open('wb') as fh:
        fh.write(('\n'.join(header) + '\n').encode())
        fh.write(data.tobytes())


def stamp_to_sec(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


def default_output_root() -> Path:
    """<workspace>/data, where <workspace> is the colcon workspace that
    contains this package's install prefix.  Works for normal and
    --symlink-install builds (the old __file__-based logic wrote into
    install/data, which is deleted by a clean rebuild)."""
    env = os.environ.get('ROMI_DATA_DIR')
    if env:
        return Path(env).expanduser()
    candidates = []
    try:
        from ament_index_python.packages import get_package_prefix
        candidates.append(Path(get_package_prefix('romi_gazebo')).resolve())
    except Exception:
        pass
    candidates.append(Path(__file__).resolve())
    for start in candidates:
        for p in [start, *start.parents]:
            if (p / 'src').is_dir() and (p / 'install').is_dir():
                return p / 'data'
    return Path.home() / 'romi_data'


# ─────────────────────────────────────────────────────────────────

class DataRecorder(Node):
    def __init__(self):
        super().__init__('data_recorder')

        self.declare_parameter('output_dir',        '')   # exact session dir (optional)
        self.declare_parameter('output_root',       '')   # parent of auto-named sessions
        self.declare_parameter('cloud_topic',       '/depth_camera/points')
        self.declare_parameter('image_topic',       '/depth_camera/image')
        self.declare_parameter('depth_topic',       '/depth_camera/depth_image')
        self.declare_parameter('cam_info_topic',    '/depth_camera/camera_info')
        self.declare_parameter('imu_topic',         '/imu')
        self.declare_parameter('odom_topic',        '/odometry/filtered')
        self.declare_parameter('raw_odom_topic',    '/model/romi/odometry')
        self.declare_parameter('pose_topic',        '/world/world_demo/dynamic_pose/info')
        self.declare_parameter('pose_frame',        'odom')
        self.declare_parameter('cloud_every_n',     3)
        self.declare_parameter('save_pointclouds',  True)
        self.declare_parameter('max_sync_dt',       0.06)  # s, RGB/depth ↔ cloud
        self.declare_parameter('frame_wait',        1.0)   # s to wait for RGB/depth/TF
        self.declare_parameter('auto_start',        True)

        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.pose_frame    = gp('pose_frame')
        self.cloud_every_n = max(1, int(gp('cloud_every_n')))
        self.save_clouds   = bool(gp('save_pointclouds'))
        self.max_sync_dt   = float(gp('max_sync_dt'))
        self.frame_wait    = float(gp('frame_wait'))

        # TF.  Lookups never block: a cloud is kept pending until the TF,
        # RGB and depth for its timestamp have arrived (or frame_wait passes).
        # The old code blocked inside the callback for 0.15 s, which on a
        # single-threaded executor can never receive the TF it waits for.
        self.tf_buffer   = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # State
        self.recording       = False
        self.output_dir      = None
        self.cloud_count     = 0
        self.rgb_count       = 0
        self.depth_count     = 0
        self.frame_idx       = 0
        self.pose_fail       = 0
        self.csv_files       = {}
        self.csv_writers     = {}
        self._colmap_f       = None
        self._cam_info       = None
        self._cam_info_saved = False
        self._images         = deque(maxlen=20)
        self._depths         = deque(maxlen=20)
        self._pending        = deque()   # (cloud msg, arrival monotonic time)
        self._romi_idx       = -1

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.session_pub = self.create_publisher(String, '/data_recorder/session_dir', latched)

        self.srv = self.create_service(SetBool, 'toggle_recording', self.toggle_cb)

        self.create_subscription(PointCloud2, gp('cloud_topic'),    self.cloud_cb,    5)
        self.create_subscription(Image,       gp('image_topic'),    self.image_cb,    10)
        self.create_subscription(Image,       gp('depth_topic'),    self.depth_cb,    10)
        self.create_subscription(CameraInfo,  gp('cam_info_topic'), self.cam_info_cb, 10)
        self.create_subscription(Imu,         gp('imu_topic'),      self.imu_cb,      50)
        self.create_subscription(Odometry,    gp('odom_topic'),     self.odom_cb,     20)
        self.create_subscription(Odometry,    gp('raw_odom_topic'), self.raw_odom_cb, 20)
        self.create_subscription(PoseArray,   gp('pose_topic'),     self.gt_cb,       10)

        # Flush CSVs regularly so a crash/kill does not lose the session
        self.create_timer(2.0, self._flush)
        self.create_timer(0.05, self._process_pending)

        if cv2 is None:
            self.get_logger().warn('python3-opencv missing: images will be saved as .raw')

        if gp('auto_start'):
            self._start()
        else:
            self.get_logger().info(
                'DataRecorder ready — call /toggle_recording (true) to start')

    # ── toggle service (pause/resume, files stay open) ───────────

    def toggle_cb(self, req, res):
        if req.data and not self.recording:
            self._start()
            res.message = f'Recording → {self.output_dir}'
        elif not req.data and self.recording:
            self.recording = False
            self.get_logger().info(
                f'⏸ Paused ({self.frame_idx} frames so far)')
            res.message = 'Paused.'
        else:
            res.message = 'Already in requested state.'
        res.success = True
        return res

    # ── session lifecycle ─────────────────────────────────────────

    def _start(self):
        if self.output_dir is None:
            self._init_session()
        else:
            self.recording = True
            self.get_logger().info(f'▶ Resumed → {self.output_dir}')

    def _init_session(self):
        p = self.get_parameter('output_dir').value
        if p:
            base = Path(p).expanduser()
        else:
            root = self.get_parameter('output_root').value
            root = Path(root).expanduser() if root else default_output_root()
            ts = datetime.now().strftime('%Y%m%d_%H%M%S')
            base = root / f'romi_capture_{ts}'

        candidate, suffix = base, 1
        while candidate.exists():
            candidate = Path(f'{base}_{suffix}')
            suffix += 1
        self.output_dir = candidate

        (self.output_dir / 'pointclouds').mkdir(parents=True, exist_ok=True)
        (self.output_dir / 'images' / 'rgb').mkdir(parents=True, exist_ok=True)
        (self.output_dir / 'images' / 'depth').mkdir(parents=True, exist_ok=True)

        pose_cols = ['x', 'y', 'z', 'qx', 'qy', 'qz', 'qw']
        odom_cols = ['timestamp', *pose_cols, 'vx', 'vy', 'vz', 'wx', 'wy', 'wz']
        self._open_csv('frames', ['frame_id', 'timestamp', 'rgb_stamp', 'depth_stamp',
                                  'pose_frame', 'camera_frame',
                                  *pose_cols, 'pose_exact', 'num_points'])
        self._open_csv('trajectory',   ['timestamp', *pose_cols])
        self._open_csv('imu',          ['timestamp', 'ax', 'ay', 'az',
                                        'wx', 'wy', 'wz', 'ox', 'oy', 'oz', 'ow'])
        self._open_csv('odometry',     odom_cols)
        self._open_csv('odometry_raw', odom_cols)
        self._open_csv('ground_truth', ['timestamp', *pose_cols])
        self._open_csv('transforms',   ['timestamp', 'parent_frame', 'child_frame',
                                        'tx', 'ty', 'tz', 'qx', 'qy', 'qz', 'qw'])

        self._colmap_f = open(self.output_dir / 'images.txt', 'w', encoding='utf-8')
        self._colmap_f.write(
            '# Image list with two lines of data per image:\n'
            '#   IMAGE_ID, QW, QX, QY, QZ, TX, TY, TZ, CAMERA_ID, NAME\n'
            '#   POINTS2D[] as (X, Y, POINT3D_ID)\n'
            f'# Poses are world→camera (OpenCV axes); world = "{self.pose_frame}" frame\n')

        self.recording = True
        self._cam_info_saved = False
        if self._cam_info is not None:
            self._save_cam_info(self._cam_info)
        self.session_pub.publish(String(data=str(self.output_dir)))
        self.get_logger().info(f'▶ Recording → {self.output_dir}')

    def _flush(self):
        for fh in self.csv_files.values():
            try:
                fh.flush()
            except Exception:
                pass
        if self._colmap_f and not self._colmap_f.closed:
            self._colmap_f.flush()

    def _close_session(self):
        # Save whatever is still waiting for data
        if self.output_dir is not None and self.csv_writers:
            self._process_pending(force=True)
        self.recording = False
        for fh in self.csv_files.values():
            try:
                fh.flush()
                fh.close()
            except Exception:
                pass
        self.csv_files.clear()
        self.csv_writers.clear()
        if self._colmap_f and not self._colmap_f.closed:
            self._colmap_f.close()
        if self.output_dir is not None:
            print(f'[data_recorder] Session closed: {self.frame_idx} frames '
                  f'({self.rgb_count} RGB, {self.depth_count} depth, '
                  f'{self.pose_fail} without exact pose) → {self.output_dir}',
                  flush=True)

    def _open_csv(self, name, header):
        fh = open(self.output_dir / f'{name}.csv', 'w', newline='', encoding='utf-8')
        w = csv.writer(fh)
        w.writerow(header)
        self.csv_files[name] = fh
        self.csv_writers[name] = w

    # ── camera info ──────────────────────────────────────────────

    def cam_info_cb(self, msg: CameraInfo):
        self._cam_info = msg
        if self.recording and not self._cam_info_saved:
            self._save_cam_info(msg)

    def _save_cam_info(self, msg: CameraInfo):
        info = {
            'width': msg.width, 'height': msg.height,
            'fx': msg.k[0], 'fy': msg.k[4], 'cx': msg.k[2], 'cy': msg.k[5],
            'K': list(msg.k), 'distortion_model': msg.distortion_model,
            'D': list(msg.d), 'R': list(msg.r), 'P': list(msg.p),
            'frame_id': msg.header.frame_id,
            'depth_png_scale': 1000.0,
            'pointcloud_axes': 'camera body frame: x forward, y left, z up',
        }
        with open(self.output_dir / 'camera_info.json', 'w') as f:
            json.dump(info, f, indent=2)
        with open(self.output_dir / 'cameras.txt', 'w') as f:
            f.write('# CAMERA_ID, MODEL, WIDTH, HEIGHT, PARAMS[]\n')
            f.write(f'1 PINHOLE {msg.width} {msg.height} '
                    f'{info["fx"]:.6f} {info["fy"]:.6f} {info["cx"]:.6f} {info["cy"]:.6f}\n')
        (self.output_dir / 'points3D.txt').write_text('# empty: poses only\n')
        self._cam_info_saved = True
        self.get_logger().info(
            f'Camera intrinsics saved: {msg.width}×{msg.height} '
            f'fx={info["fx"]:.1f} fy={info["fy"]:.1f}')

    # ── image buffers ─────────────────────────────────────────────

    def image_cb(self, msg: Image):
        self._images.append(msg)
        self._process_pending()

    def depth_cb(self, msg: Image):
        self._depths.append(msg)
        self._process_pending()

    def _nearest(self, buf, t):
        best, best_dt = None, float('inf')
        for m in buf:
            dt = abs(stamp_to_sec(m.header.stamp) - t)
            if dt < best_dt:
                best, best_dt = m, dt
        return best if best_dt <= self.max_sync_dt else None

    # ── point cloud (frame trigger) ───────────────────────────────

    def cloud_cb(self, msg: PointCloud2):
        if not self.recording:
            return
        self.cloud_count += 1
        if self.cloud_count % self.cloud_every_n != 0:
            return
        self._pending.append((msg, time.monotonic()))
        while len(self._pending) > 30:            # never grow unbounded
            self._save_frame(*self._pending.popleft()[:1], force=True)

    def _process_pending(self, force: bool = False):
        while self._pending:
            msg, arrived = self._pending[0]
            late = force or (time.monotonic() - arrived) > self.frame_wait
            if not self._save_frame(msg, force=late):
                return                              # keep waiting (in order)
            self._pending.popleft()

    def _save_frame(self, msg: PointCloud2, force: bool = False) -> bool:
        """Write one frame. Returns False (without writing) if RGB, depth or
        the exact TF are not available yet and force is False."""
        ts = stamp_to_sec(msg.header.stamp)
        cam_frame = msg.header.frame_id
        img = self._nearest(self._images, ts)
        dep = self._nearest(self._depths, ts)
        pose, exact = self._lookup(self.pose_frame, cam_frame, msg.header.stamp,
                                   allow_latest=force)
        if not force and (img is None or dep is None or not exact):
            return False
        if pose is None:
            self.pose_fail += 1
            self.get_logger().warn(
                f'No TF {self.pose_frame}→{cam_frame}; frame skipped',
                throttle_duration_sec=5.0)
            return True
        if not exact:
            self.pose_fail += 1
        idx = self.frame_idx

        n_pts = 0
        if self.save_clouds:
            xyz, rgb = cloud_to_numpy(msg)
            n_pts = len(xyz)
            if n_pts:
                write_ply_binary(self.output_dir / 'pointclouds' / f'cloud_{idx:06d}.ply',
                                 xyz, rgb)

        if img is not None:
            self._save_rgb(img, self.output_dir / 'images' / 'rgb' / f'frame_{idx:06d}.jpg')
            self.rgb_count += 1
        if dep is not None:
            self._save_depth(dep, self.output_dir / 'images' / 'depth' / f'frame_{idx:06d}.png')
            self.depth_count += 1

        t, q = pose
        self.csv_writers['frames'].writerow([
            idx, f'{ts:.6f}',
            f'{stamp_to_sec(img.header.stamp):.6f}' if img else '',
            f'{stamp_to_sec(dep.header.stamp):.6f}' if dep else '',
            self.pose_frame, cam_frame,
            *(f'{v:.6f}' for v in (*t, *q)), int(exact), n_pts])
        self.csv_writers['transforms'].writerow([
            f'{ts:.6f}', self.pose_frame, cam_frame,
            *(f'{v:.6f}' for v in (*t, *q))])

        if img is not None:
            qw, qx, qy, qz, tx, ty, tz = colmap_world_to_camera(t, q)
            self._colmap_f.write(
                f'{idx + 1} {qw:.9f} {qx:.9f} {qy:.9f} {qz:.9f} '
                f'{tx:.6f} {ty:.6f} {tz:.6f} 1 frame_{idx:06d}.jpg\n\n')

        for parent, child in (('odom', 'base_link'), ('map', 'odom')):
            self._record_tf(parent, child, msg.header.stamp, ts)

        self.frame_idx += 1
        self.get_logger().info(
            f'Saved frame_{idx:06d} ({n_pts} pts, RGB={"✓" if img else "✗"}, '
            f'depth={"✓" if dep else "✗"}, pose={"exact" if exact else "latest"})',
            throttle_duration_sec=2.0)
        return True

    def _lookup(self, parent, child, stamp, allow_latest=True):
        """Non-blocking. Return (((x,y,z),(qx,qy,qz,qw)), exact) or (None, False)."""
        attempts = [(Time.from_msg(stamp), True)]
        if allow_latest:
            attempts.append((Time(), False))
        for when, exact in attempts:
            try:
                tf = self.tf_buffer.lookup_transform(parent, child, when)
            except TransformException:
                continue
            tr, r = tf.transform.translation, tf.transform.rotation
            return ((tr.x, tr.y, tr.z), (r.x, r.y, r.z, r.w)), exact
        return None, False

    def _record_tf(self, parent, child, stamp, ts):
        try:
            tf = self.tf_buffer.lookup_transform(parent, child, Time.from_msg(stamp))
        except TransformException:
            return
        t, r = tf.transform.translation, tf.transform.rotation
        self.csv_writers['transforms'].writerow([
            f'{ts:.6f}', parent, child,
            f'{t.x:.6f}', f'{t.y:.6f}', f'{t.z:.6f}',
            f'{r.x:.6f}', f'{r.y:.6f}', f'{r.z:.6f}', f'{r.w:.6f}'])

    # ── image writers ─────────────────────────────────────────────

    @staticmethod
    def _image_array(msg: Image, dtype, channels):
        itemsize = np.dtype(dtype).itemsize
        row = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(msg.height, msg.step)
        row = np.ascontiguousarray(row[:, :msg.width * channels * itemsize])
        arr = row.view(dtype).reshape(msg.height, msg.width, channels)
        if msg.is_bigendian != (np.dtype(dtype).byteorder == '>'):
            if itemsize > 1:
                arr = arr.byteswap()
        return arr

    def _save_rgb(self, msg: Image, path: Path):
        enc = msg.encoding.lower()
        if cv2 is None or enc not in ('rgb8', 'bgr8', 'rgba8', 'bgra8', 'mono8'):
            path.with_suffix('.raw').write_bytes(bytes(msg.data))
            return
        ch = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4, 'mono8': 1}[enc]
        arr = self._image_array(msg, np.uint8, ch)
        conv = {'rgb8': cv2.COLOR_RGB2BGR, 'rgba8': cv2.COLOR_RGBA2BGR,
                'bgra8': cv2.COLOR_BGRA2BGR}.get(enc)
        if conv is not None:
            arr = cv2.cvtColor(arr, conv)
        cv2.imwrite(str(path), arr, [cv2.IMWRITE_JPEG_QUALITY, 95])

    def _save_depth(self, msg: Image, path: Path):
        """32FC1 metres → 16-bit PNG millimetres (0 = invalid)."""
        enc = msg.encoding.lower()
        if cv2 is None or enc not in ('32fc1', '16uc1'):
            path.with_suffix('.raw').write_bytes(bytes(msg.data))
            self.get_logger().warn(f'Depth saved raw (encoding {msg.encoding})',
                                   throttle_duration_sec=10.0)
            return
        if enc == '32fc1':
            arr = self._image_array(msg, np.float32, 1)[:, :, 0]
            arr = np.nan_to_num(arr, nan=0.0, posinf=0.0, neginf=0.0)
            depth_mm = np.round(arr * 1000.0).clip(0, 65535).astype(np.uint16)
        else:
            depth_mm = self._image_array(msg, np.uint16, 1)[:, :, 0]
        cv2.imwrite(str(path), depth_mm)

    # ── high-rate streams ─────────────────────────────────────────

    def imu_cb(self, msg: Imu):
        if not self.recording:
            return
        a, w, q = msg.linear_acceleration, msg.angular_velocity, msg.orientation
        self.csv_writers['imu'].writerow([
            f'{stamp_to_sec(msg.header.stamp):.6f}',
            f'{a.x:.6f}', f'{a.y:.6f}', f'{a.z:.6f}',
            f'{w.x:.6f}', f'{w.y:.6f}', f'{w.z:.6f}',
            f'{q.x:.6f}', f'{q.y:.6f}', f'{q.z:.6f}', f'{q.w:.6f}'])

    @staticmethod
    def _odom_row(msg: Odometry):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        v, w = msg.twist.twist.linear, msg.twist.twist.angular
        return [f'{stamp_to_sec(msg.header.stamp):.6f}',
                f'{p.x:.6f}', f'{p.y:.6f}', f'{p.z:.6f}',
                f'{q.x:.6f}', f'{q.y:.6f}', f'{q.z:.6f}', f'{q.w:.6f}',
                f'{v.x:.6f}', f'{v.y:.6f}', f'{v.z:.6f}',
                f'{w.x:.6f}', f'{w.y:.6f}', f'{w.z:.6f}']

    def odom_cb(self, msg: Odometry):
        if not self.recording:
            return
        row = self._odom_row(msg)
        self.csv_writers['odometry'].writerow(row)
        self.csv_writers['trajectory'].writerow(row[:8])

    def raw_odom_cb(self, msg: Odometry):
        if self.recording:
            self.csv_writers['odometry_raw'].writerow(self._odom_row(msg))

    def gt_cb(self, msg: PoseArray):
        if not self.recording or not msg.poses:
            return
        if self._romi_idx < 0:
            # PoseArray carries no names; pick the entity nearest the spawn
            # pose (1, 1) on the first message and keep that index.
            best, best_d = -1, 1.0
            for i, pose in enumerate(msg.poses):
                d = np.hypot(pose.position.x - 1.0, pose.position.y - 1.0)
                if d < best_d:
                    best_d, best = d, i
            self._romi_idx = max(best, 0)
        if self._romi_idx >= len(msg.poses):
            return
        p, q = msg.poses[self._romi_idx].position, msg.poses[self._romi_idx].orientation
        self.csv_writers['ground_truth'].writerow([
            f'{stamp_to_sec(msg.header.stamp):.6f}',
            f'{p.x:.6f}', f'{p.y:.6f}', f'{p.z:.6f}',
            f'{q.x:.6f}', f'{q.y:.6f}', f'{q.z:.6f}', f'{q.w:.6f}'])


def main(args=None):
    rclpy.init(args=args)
    node = DataRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception:
        # On SIGINT rclpy (Humble) may raise ExternalShutdownException or a
        # RuntimeError from a half-destroyed subscription; both are a normal
        # shutdown.  Anything raised while the context is still valid is real.
        if rclpy.ok():
            raise
    finally:
        node._close_session()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
