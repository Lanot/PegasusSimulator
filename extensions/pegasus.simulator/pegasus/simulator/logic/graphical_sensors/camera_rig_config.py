"""Ideal stereo/RGB-D geometry. This module deliberately has no Kit imports.

The RealSense presets describe nominal geometry, not factory calibration or an
active-IR/stereo-matching noise model. Angles are intrinsic ZYX (yaw,pitch,roll)
in degrees, mapping the rig's forward/left/up axes into the vehicle FLU frame.
"""
import copy
import math
import re


PRESETS = {
    'generic': {'baseline': 0.10, 'imu': False},
    'd435': {'baseline': 0.05, 'imu': False},
    'd435i': {'baseline': 0.05, 'imu': True},
    'd455': {'baseline': 0.095, 'imu': True},
}


def positive(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
        raise ValueError(f'{name} must be a finite positive number')
    return float(value)


def vector(value, name, size=3):
    if not isinstance(value, (list, tuple)) or len(value) != size:
        raise ValueError(f'{name} must contain {size} numbers')
    if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in value):
        raise ValueError(f'{name} must contain finite numbers')
    return [float(v) for v in value]


def resolution(value, name):
    if not isinstance(value, (list, tuple)) or len(value) != 2 or any(
            isinstance(v, bool) or not isinstance(v, int) or v <= 0 for v in value):
        raise ValueError(f'{name} must contain two positive integer pixel counts')
    return list(value)


def intrinsics(value, size, fov):
    if value is None:
        return [size[0] / (2 * math.tan(math.radians(fov[0]) / 2)),
                size[1] / (2 * math.tan(math.radians(fov[1]) / 2)),
                size[0] / 2, size[1] / 2]
    values = vector(value, 'intrinsics [fx,fy,cx,cy]', 4)
    positive(values[0], 'fx')
    positive(values[1], 'fy')
    return values


def normalize_config(config=None, kind='stereo'):
    if kind not in ('stereo', 'rgbd', 'realsense'):
        raise ValueError(f'Unknown camera rig kind: {kind}')
    if config is not None and not isinstance(config, dict):
        raise ValueError('camera rig config must be a mapping')
    c = copy.deepcopy(config or {})
    allowed = {'model', 'position', 'orientation', 'frequency', 'resolution', 'color_resolution',
               'intrinsics', 'color_intrinsics', 'baseline', 'color_position', 'clipping_range',
               'color', 'depth', 'aligned_depth', 'pointcloud', 'ros_only', 'publish_tf',
               'frame_prefix', 'parent_frame', 'imu'}
    if set(c) - allowed:
        raise ValueError(f'Unknown camera rig settings: {sorted(set(c) - allowed)}')
    model = c.get('model', 'd435' if kind == 'realsense' else 'generic')
    if not isinstance(model, str) or model.lower() not in PRESETS:
        raise ValueError(f'camera model must be one of {sorted(PRESETS)}')
    c['model'] = model.lower()
    preset = PRESETS[c['model']]
    for name, default in [('color', kind != 'stereo'), ('depth', kind != 'stereo'),
                          ('ros_only', True), ('publish_tf', True), ('pointcloud', False)]:
        c.setdefault(name, default)
        if not isinstance(c[name], bool):
            raise ValueError(f'{name} must be a boolean')
    c.setdefault('aligned_depth', c['color'] and c['depth'])
    if not isinstance(c['aligned_depth'], bool):
        raise ValueError('aligned_depth must be a boolean')
    if kind == 'rgbd' and not c['color']:
        raise ValueError('rgbd_camera requires color: true')
    if c['aligned_depth'] and not (c['color'] and c['depth']):
        raise ValueError('aligned_depth requires color and depth')
    if c['pointcloud'] and not c['depth']:
        raise ValueError('pointcloud requires depth')
    c['position'] = vector(c.get('position', [0.30, 0, 0]), 'position')
    c['orientation'] = vector(c.get('orientation', [0, 0, 0]), 'orientation')
    c['color_position'] = vector(c.get('color_position', [0, 0, 0]), 'color_position')
    c['frequency'] = positive(c.get('frequency', 25), 'frequency')
    if not c['frequency'].is_integer():
        raise ValueError('camera frequency must be an integer in Hz')
    c['baseline'] = positive(c.get('baseline', preset['baseline']), 'baseline')
    c['resolution'] = resolution(c.get('resolution', [640, 480]), 'resolution')
    c['color_resolution'] = resolution(c.get('color_resolution', c['resolution']), 'color_resolution')
    # D400 VGA and HD modes have different nominal fields of view.
    w, h = c['resolution']
    stereo_fov = (87, 58) if abs(w / h - 16 / 9) < 0.01 else (75, 62)
    c['intrinsics'] = intrinsics(c.get('intrinsics'), c['resolution'], stereo_fov)
    color_fov = stereo_fov if c['model'] == 'd455' else (69, 42)
    c['color_intrinsics'] = intrinsics(c.get('color_intrinsics'), c['color_resolution'], color_fov)
    c['clipping_range'] = vector(c.get('clipping_range', [0.01, 100]), 'clipping_range', 2)
    if not 0 < c['clipping_range'][0] < c['clipping_range'][1]:
        raise ValueError('clipping_range requires 0 < near < far')
    for key in ('frame_prefix', 'parent_frame'):
        if key in c and (not isinstance(c[key], str) or not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_/]*', c[key])):
            raise ValueError(f'{key} must be a nonempty relative TF frame name')
    imu = c.setdefault('imu', {})
    if not isinstance(imu, dict) or set(imu) - {'enabled', 'frequency', 'position', 'gyroscope', 'accelerometer'}:
        raise ValueError('imu must contain enabled, frequency, position and optional noise settings')
    imu.setdefault('enabled', preset['imu'])
    if not isinstance(imu['enabled'], bool):
        raise ValueError('imu.enabled must be a boolean')
    imu['frequency'] = positive(imu.get('frequency', 250), 'imu.frequency')
    imu['position'] = vector(imu.get('position', [0, 0, 0]), 'imu.position')
    for sensor in ('gyroscope', 'accelerometer'):
        if sensor not in imu:
            continue
        if not isinstance(imu[sensor], dict):
            raise ValueError(f'imu.{sensor} must be a mapping')
        for key, value in imu[sensor].items():
            if key not in {'noise_density', 'random_walk', 'bias_correlation_time', 'turn_on_bias_sigma'}:
                raise ValueError(f'Unknown imu.{sensor} setting: {key}')
            if key == 'bias_correlation_time':
                positive(value, f'imu.{sensor}.{key}')
            elif isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value < 0:
                raise ValueError(f'imu.{sensor}.{key} must be finite and nonnegative')
    return c


def stream_specs(config, kind='stereo'):
    """Rectified, parallel views in rig FLU axes; right is optical +X."""
    c = config
    specs = {}
    if kind != 'rgbd':
        for name, sign in [('left', 1), ('right', -1)]:
            specs[name] = {'position': [0, sign * c['baseline'] / 2, 0],
                           'resolution': c['resolution'], 'intrinsics': c['intrinsics']}
    if c['color']:
        specs['color'] = {'position': c['color_position'], 'resolution': c['color_resolution'],
                          'intrinsics': c['color_intrinsics']}
    return specs


def projection(intrinsic, baseline=0):
    fx, fy, cx, cy = intrinsic
    return [fx, 0, cx, -fx * baseline, 0, fy, cy, 0, 0, 0, 1, 0]
