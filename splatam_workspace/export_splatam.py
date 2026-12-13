#!/usr/bin/env python3
"""
export_splatam.py — convert a Romi capture session into a SplaTAM dataset.

SplaTAM (https://github.com/spla-tam/SplaTAM) has no live ROS API; it runs on
datasets via `python scripts/splatam.py <config>`.  This script writes a
recorded `romi_capture_*` session in SplaTAM's "nerfcapture" format:

    <out_dir>/<scene>/
        transforms.json      fl_x, fl_y, cx, cy, w, h, frames[{file_path, transform_matrix}]
        rgb/<i>.png
        depth/<i>.png        uint16, value = depth_m * 6553.5  (loader's png_depth_scale)

Poses are camera-to-world in the OpenGL/ARKit convention the loader expects
(it applies P @ c2w @ P.T with P = diag(1,-1,-1,1)).  SplaTAM only uses them
for the first frame / evaluation; tracking is done from the images.

Usage:
    python3 export_splatam.py <session_dir> [--out ~/SplaTAM/data/Romi] [--scene romi]
                              [--stride 1] [--max-frames 0]

Needs only numpy + opencv (no ROS, no GPU).
"""

import argparse
import csv
import json
import math
import sys
from pathlib import Path

import cv2
import numpy as np

PNG_DEPTH_SCALE = 6553.5          # hard-coded in SplaTAM's NeRFCaptureDataset

# Columns of R = OpenGL camera axes expressed in the camera *body* frame
# (body: x forward, y left, z up; GL: x right, y up, z backward).
R_BODY_GL = np.array([[0.0, 0.0, -1.0],
                      [-1.0, 0.0, 0.0],
                      [0.0, 1.0, 0.0]])


def quat_to_rot(qx, qy, qz, qw):
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw) or 1.0
    qx, qy, qz, qw = qx / n, qy / n, qz / n, qw / n
    return np.array([
        [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)],
    ])


def c2w_gl(t, q):
    """Camera body pose (t, (qx,qy,qz,qw)) in world → 4×4 OpenGL c2w."""
    T = np.eye(4)
    T[:3, :3] = quat_to_rot(*q) @ R_BODY_GL
    T[:3, 3] = t
    return T


def load_frames(session: Path):
    """Return list of (frame_idx, (x,y,z), (qx,qy,qz,qw))."""
    frames_csv = session / 'frames.csv'
    out = []
    if frames_csv.exists():
        with frames_csv.open() as f:
            for row in csv.DictReader(f):
                if not row.get('rgb_stamp') or not row.get('depth_stamp'):
                    continue
                t = tuple(float(row[k]) for k in ('x', 'y', 'z'))
                q = tuple(float(row[k]) for k in ('qx', 'qy', 'qz', 'qw'))
                out.append((int(row['frame_id']), t, q))
        return out

    # Legacy sessions (old recorder): images.txt held the camera->odom pose
    # (not a real COLMAP world->camera pose) as "ID QW QX QY QZ TX TY TZ 1 NAME".
    legacy = session / 'images.txt'
    if legacy.exists():
        print('frames.csv not found — using legacy images.txt poses', file=sys.stderr)
        for line in legacy.read_text().splitlines():
            parts = line.split()
            if len(parts) != 10 or line.startswith('#'):
                continue
            idx = int(parts[0])
            qw, qx, qy, qz, tx, ty, tz = map(float, parts[1:8])
            out.append((idx, (tx, ty, tz), (qx, qy, qz, qw)))
        return out
    sys.exit(f'No frames.csv or images.txt in {session}')


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('session', type=Path, help='romi_capture_* folder')
    ap.add_argument('--out', type=Path, default=Path('./data/Romi'),
                    help='dataset base dir (SplaTAM config basedir)')
    ap.add_argument('--scene', default=None, help='scene name (default: session name)')
    ap.add_argument('--stride', type=int, default=1)
    ap.add_argument('--max-frames', type=int, default=0)
    args = ap.parse_args()

    session = args.session.expanduser().resolve()
    info_path = session / 'camera_info.json'
    if not info_path.exists():
        sys.exit(f'{info_path} missing')
    info = json.loads(info_path.read_text())

    frames = load_frames(session)[::max(1, args.stride)]
    if args.max_frames > 0:
        frames = frames[:args.max_frames]

    scene_dir = args.out.expanduser() / (args.scene or session.name)
    (scene_dir / 'rgb').mkdir(parents=True, exist_ok=True)
    (scene_dir / 'depth').mkdir(parents=True, exist_ok=True)

    meta = {'fl_x': info['fx'], 'fl_y': info['fy'], 'cx': info['cx'], 'cy': info['cy'],
            'w': info['width'], 'h': info['height'],
            'integer_depth_scale': 1.0 / PNG_DEPTH_SCALE, 'frames': []}

    n = 0
    for idx, t, q in frames:
        rgb_p = session / 'images' / 'rgb' / f'frame_{idx:06d}.jpg'
        dep_p = session / 'images' / 'depth' / f'frame_{idx:06d}.png'
        if not rgb_p.exists() or not dep_p.exists():
            continue
        rgb = cv2.imread(str(rgb_p), cv2.IMREAD_COLOR)
        depth_mm = cv2.imread(str(dep_p), cv2.IMREAD_UNCHANGED)
        if rgb is None or depth_mm is None:
            continue
        depth = (depth_mm.astype(np.float64) * (PNG_DEPTH_SCALE / 1000.0))
        depth = np.round(depth).clip(0, 65535).astype(np.uint16)

        # RGB and depth must share the file name: the loader derives the
        # depth path by replacing "rgb" with "depth".
        cv2.imwrite(str(scene_dir / 'rgb' / f'{n}.png'), rgb)
        cv2.imwrite(str(scene_dir / 'depth' / f'{n}.png'), depth)
        meta['frames'].append({'file_path': f'rgb/{n}.png',
                               'depth_path': f'depth/{n}.png',
                               'transform_matrix': c2w_gl(t, q).tolist()})
        n += 1

    if n == 0:
        sys.exit('No complete RGB+depth+pose frames found')
    (scene_dir / 'transforms.json').write_text(json.dumps(meta, indent=2))
    print(f'Wrote {n} frames → {scene_dir}')
    print('Next (inside the SplaTAM repo):\n'
          f'  ROMI_DATA={args.out.expanduser().resolve()} ROMI_SCENE={scene_dir.name} '
          'python scripts/splatam.py configs/romi/splatam.py')


if __name__ == '__main__':
    main()
