#!/usr/bin/env python3
"""Print ideal OpenVINS stereo calibration from an AS2 rig YAML, without Kit.

Run from a ROS/system Python with numpy, scipy and PyYAML installed. The output
describes this simulated geometry, not a physical RealSense factory calibration.
"""
import argparse
import importlib.util
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
import yaml


class OpenCVYamlDumper(yaml.SafeDumper):
    """OpenCV FileStorage rejects PyYAML's default indentless block sequences."""

    def ignore_aliases(self, data):
        return True  # OpenCV's YAML subset does not resolve YAML anchors/aliases.


OpenCVYamlDumper.add_representer(list, lambda dumper, values: dumper.represent_sequence(
    'tag:yaml.org,2002:seq', values, flow_style=True))


def calibration(sensor, imu_axes='frd'):
    root = Path(__file__).resolve().parents[1]
    filename = root / 'extensions/pegasus.simulator/pegasus/simulator/logic/graphical_sensors/camera_rig_config.py'
    spec = importlib.util.spec_from_file_location('rig_geometry', filename)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    kind = {'stereo_camera': 'stereo', 'realsense_camera': 'realsense'}.get(sensor['model_type'])
    if kind is None:
        raise ValueError('OpenVINS stereo export requires stereo_camera or realsense_camera')
    c = module.normalize_config(sensor.get('config'), kind)
    if imu_axes == 'rig' and not c['imu']['enabled']:
        raise ValueError('--imu-axes rig requires the rig IMU to be enabled')
    rotation = Rotation.from_euler('ZYX', c['orientation'], degrees=True).as_matrix()
    optical = np.array([[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]])
    if imu_axes == 'rig':
        imu_from_body = rotation.T
        imu_position = np.asarray(c['position']) + rotation @ np.asarray(c['imu']['position'])
    else:
        imu_from_body = np.diag([1., -1., -1.]) if imu_axes == 'frd' else np.eye(3)
        imu_position = np.zeros(3)
    result = {}
    for index, view in enumerate(('left', 'right')):
        info = module.stream_specs(c, kind)[view]
        transform = np.eye(4)
        transform[:3, :3] = imu_from_body @ rotation @ optical
        transform[:3, 3] = imu_from_body @ (
            np.asarray(c['position']) + rotation @ np.asarray(info['position']) - imu_position)
        transform[abs(transform) < 1e-12] = 0
        result[f'cam{index}'] = {
            'T_imu_cam': transform.tolist(), 'cam_overlaps': [1 - index],
            'camera_model': 'pinhole', 'distortion_model': 'radtan',
            'distortion_coeffs': [0., 0., 0., 0.], 'intrinsics': info['intrinsics'],
            'resolution': info['resolution'], 'timeshift_cam_imu': 0.,
            'rostopic': sensor['model_name'] + '/' + view + '/image_raw',
        }
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--world', type=Path, required=True)
    parser.add_argument('--drone', default='drone0')
    parser.add_argument('--camera', default='camera')
    parser.add_argument('--imu-axes', choices=('frd', 'flu', 'rig'), default='frd',
                        help='FRD PX4 bridge; FLU MAVROS; or the optional rig-local FLU IMU')
    args = parser.parse_args()
    def payloads(items):
        for item in items:
            if item.get('model_type') in ('gimbal_position', 'gimbal_speed'):
                nested = item.get('payload', [])
                yield from payloads([nested] if isinstance(nested, dict) else nested)
            else:
                yield item
    try:
        world = yaml.safe_load(args.world.read_text())
        drone = next(d for d in world['drones'] if d['model_name'] == args.drone)
        sensor = next(s for s in payloads(drone['payload']) if s.get('model_name') == args.camera)
        result = calibration(sensor, args.imu_axes)
    except (ValueError, KeyError, StopIteration, OSError, yaml.YAMLError) as error:
        parser.error(f'Cannot export selected camera: {error or "drone/camera not found"}')
    print('%YAML:1.0')
    print(yaml.dump(result, Dumper=OpenCVYamlDumper, sort_keys=False, width=1000), end='')


if __name__ == '__main__':
    main()
