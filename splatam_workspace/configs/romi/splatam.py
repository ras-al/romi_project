# SplaTAM config for Romi datasets exported with export_splatam.py.
#
# Copy this file to <SplaTAM>/configs/romi/splatam.py and run from the
# SplaTAM repo root:
#   ROMI_DATA=/abs/path/data/Romi ROMI_SCENE=<scene> \
#       python scripts/splatam.py configs/romi/splatam.py
#
# It reuses SplaTAM's own iPhone/NeRFCapture config (same dataset loader)
# and only overrides what differs for Romi's 640x480 Gazebo RGB-D camera.
import json
import os
from importlib.machinery import SourceFileLoader

_here = os.path.dirname(os.path.abspath(__file__))
_iphone = SourceFileLoader(
    'iphone_splatam', os.path.join(_here, '..', 'iphone', 'splatam.py')).load_module()

base_dir = os.environ.get('ROMI_DATA', './data/Romi')
scene_name = os.environ.get('ROMI_SCENE', 'romi')

with open(os.path.join(base_dir, scene_name, 'transforms.json')) as _f:
    _meta = json.load(_f)
num_frames = len(_meta['frames'])
height, width = int(_meta['h']), int(_meta['w'])

config = _iphone.config
config['workdir'] = f'./experiments/Romi/{scene_name}'
config['run_name'] = 'SplaTAM_Romi'
config['num_frames'] = num_frames
config['keyframe_every'] = 5
config['data'].update(
    dataset_name='nerfcapture',
    basedir=base_dir,
    sequence=scene_name,
    desired_image_height=height,
    desired_image_width=width,
    densification_image_height=height // 2,
    densification_image_width=width // 2,
    num_frames=num_frames,
)

seed = config['seed']
