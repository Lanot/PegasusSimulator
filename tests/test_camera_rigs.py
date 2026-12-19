"""Offline geometry, mounted-IMU and native ROS graph contract tests."""
import importlib
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import types
import unittest
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / 'extensions/pegasus.simulator/pegasus/simulator'

# Load only the pure sensor modules, without starting Kit through package __init__.
for name, path in [('pegasus', PACKAGE.parent), ('pegasus.simulator', PACKAGE),
                   ('pegasus.simulator.logic', PACKAGE / 'logic'),
                   ('pegasus.simulator.logic.sensors', PACKAGE / 'logic/sensors'),
                   ('pegasus.simulator.logic.graphical_sensors', PACKAGE / 'logic/graphical_sensors'),
                   ('pegasus.simulator.logic.backends', PACKAGE / 'logic/backends')]:
    module = types.ModuleType(name)
    module.__path__ = [str(path)]
    sys.modules[name] = module
sensor_module = importlib.import_module('pegasus.simulator.logic.sensors.sensor')
sys.modules['pegasus.simulator.logic.sensors'].Sensor = sensor_module.Sensor
cfg = importlib.import_module('pegasus.simulator.logic.graphical_sensors.camera_rig_config')
rig_module = importlib.import_module('pegasus.simulator.logic.graphical_sensors.camera_rig')
State = importlib.import_module('pegasus.simulator.logic.state').State
CameraIMU = importlib.import_module('pegasus.simulator.logic.sensors.camera_imu').CameraIMU
publisher_module = importlib.import_module('pegasus.simulator.logic.backends.camera_rig_ros2')


def message():
    return types.SimpleNamespace(header=types.SimpleNamespace(frame_id='', stamp=None), child_frame_id='',
        transform=types.SimpleNamespace(translation=types.SimpleNamespace(x=0., y=0., z=0.),
                                        rotation=types.SimpleNamespace(x=0., y=0., z=0., w=1.)))


class GeometryTests(unittest.TestCase):
    def test_preset_baselines_and_imu_presence(self):
        for model, baseline, enabled in [('d435', .05, False), ('d435i', .05, True), ('d455', .095, True)]:
            c = cfg.normalize_config({'model': model}, 'realsense')
            self.assertEqual(c['baseline'], baseline)
            self.assertEqual(c['imu']['enabled'], enabled)

    def test_stereo_projection_and_optical_axes(self):
        c = cfg.normalize_config({'model': 'd455'}, 'realsense')
        s = cfg.stream_specs(c, 'realsense')
        baseline = np.array(s['right']['position']) - np.array(s['left']['position'])
        np.testing.assert_allclose(rig_module.OPTICAL_TO_FLU.T @ baseline, [.095, 0, 0])
        self.assertAlmostEqual(cfg.projection(c['intrinsics'], .095)[3], -c['intrinsics'][0] * .095)
        np.testing.assert_allclose(rig_module.OPTICAL_TO_FLU[:, 2], [1, 0, 0])
        down = Rotation.from_euler('ZYX', [0, 90, 0], degrees=True).apply(rig_module.OPTICAL_TO_FLU[:, 2])
        np.testing.assert_allclose(down, [0, 0, -1], atol=1e-15)

    def test_rgbd_is_one_colocated_view(self):
        c = cfg.normalize_config({}, 'rgbd')
        self.assertEqual(list(cfg.stream_specs(c, 'rgbd')), ['color'])
        self.assertTrue(c['depth'] and c['aligned_depth'])
        self.assertFalse(c['imu']['enabled'])

    def test_explicit_intrinsics_and_unequal_color_resolution(self):
        c = cfg.normalize_config({'intrinsics': [400, 410, 310, 230],
            'color_resolution': [1280, 720], 'color_intrinsics': [800, 810, 640, 360]}, 'realsense')
        s = cfg.stream_specs(c, 'realsense')
        self.assertEqual(s['left']['intrinsics'], [400, 410, 310, 230])
        self.assertEqual(s['color']['resolution'], [1280, 720])

    def test_rejects_invalid_geometry_and_modes(self):
        invalid = [{'baseline': 0}, {'baseline': float('nan')}, {'frequency': 12.5},
                   {'resolution': [640, 0]}, {'intrinsics': [0, 400, 320, 240]},
                   {'position': [0, 0]}, {'orientation': [0, float('inf'), 0]},
                   {'clipping_range': [.1, .01]}, {'model': 'unknown'},
                   {'depth': False, 'pointcloud': True}, {'depth': False, 'aligned_depth': True},
                   {'frame_prefix': '/drone0'}, {'imu': {'enabled': 'false'}},
                   {'imu': {'gyroscope': {'bias_correlation_time': 0}}}, {'typo': True}]
        for settings in invalid:
            with self.subTest(settings=settings), self.assertRaises(ValueError):
                cfg.normalize_config(settings, 'realsense')

    def test_compound_physical_sensors_are_distinct(self):
        self.assertEqual(rig_module.StereoCamera('stereo').physical_sensors, [])
        rig = rig_module.RealSenseCamera('depthcam', {'model': 'd435i'})
        self.assertEqual(len(rig.physical_sensors), 1)
        self.assertEqual(rig.physical_sensors[0].sensor_type, 'CameraIMU')


class MountedImuTests(unittest.TestCase):
    def sensor(self, **extra):
        c = cfg.normalize_config({'model': 'd435i', 'position': [0, 0, 0], **extra}, 'realsense')
        for part in ['gyroscope', 'accelerometer']:
            c['imu'][part] = {'noise_density': 0., 'random_walk': 0.}
        imu = CameraIMU('rig', c)
        imu.initialize(types.SimpleNamespace(prim_path='/World/drone0'), 0, 0, 0)
        imu.start()
        return imu

    def test_stationary_gravity_is_flu_and_no_initial_velocity_spike(self):
        imu = self.sensor()
        state = State()
        state.linear_velocity = np.array([3., 0., 0.])
        data = imu.update(state, .004)
        np.testing.assert_allclose(data['linear_acceleration'], [0, 0, 9.80665], atol=1e-10)
        self.assertEqual(data['frame_id'], 'drone0_rig_imu_frame')

    def test_rig_mount_rotates_gravity_and_gyro(self):
        imu = self.sensor(orientation=[0, 90, 0])
        state = State()
        state.angular_velocity = np.array([0., 0., 1.])
        data = imu.update(state, .004)
        np.testing.assert_allclose(data['linear_acceleration'], [-9.80665, 0, 0], atol=1e-10)
        np.testing.assert_allclose(data['angular_velocity'], [-1, 0, 0], atol=1e-10)

    def test_lever_arm_includes_centripetal_acceleration(self):
        imu = self.sensor(position=[.1, .05, 0], imu={'frequency': 1000})
        state = State()
        state.angular_velocity = np.array([0., 0., 1.])
        for index in range(11):
            state.attitude = Rotation.from_rotvec([0, 0, index * .001]).as_quat()
            data = imu.update(state, .001)
        np.testing.assert_allclose(data['linear_acceleration'], [-.1, -.05, 9.80665], atol=1e-3)

    def test_rate_gating_and_restart(self):
        imu = self.sensor()
        self.assertIsNotNone(imu.update(State(), .002))
        self.assertIsNone(imu.update(State(), .002))
        self.assertIsNotNone(imu.update(State(), .002))
        imu.start()
        self.assertIsNotNone(imu.update(State(), .002))


class CameraLifecycleTests(unittest.TestCase):
    def test_all_views_start_together_with_wxyz_and_common_tick_rate(self):
        recorded, cameras = {}, []
        class Attribute:
            def __init__(self, key): self.key = key
            def Set(self, value): recorded[self.key] = value; return True
        class Xform:
            def AddTranslateOp(self): return Attribute('translation')
            def AddOrientOp(self): return Attribute('quaternion')
        class Camera:
            def __init__(self, prim_path, frequency, resolution):
                self.prim_path = prim_path
                self._render_product_path = '/Render' + prim_path
                self.calls = []; cameras.append(self)
            def set_local_pose(self, position, orientation, camera_axes):
                self.position = position; self.orientation = orientation; self.axes = camera_axes
            def initialize(self): self.calls.append('initialize')
            def set_lens_distortion_model(self, model): self.model = model
            def set_resolution(self, size, maintain_square_pixels): self.resolution = size
            def set_clipping_range(self, near, far): self.clipping = (near, far)
            def set_opencv_pinhole_properties(self, **values): self.intrinsic = values
            def set_frequency(self, rate): self.rate = rate
            def pause(self): self.calls.append('pause')
            def detach_annotator(self, annotator): self.calls.append('detach:' + annotator)
            def add_distance_to_image_plane_to_frame(self): self.calls.append('depth')
        class Prim:
            def __init__(self, path): self.path = path
            def ApplyAPI(self, name): return name == 'OmniSensorAPI'
            def GetAttribute(self, name): return Attribute(self.path + ':' + name)
        stage = types.SimpleNamespace(GetPrimAtPath=lambda path: Prim(path))
        usd = types.SimpleNamespace(get_context=lambda: types.SimpleNamespace(get_stage=lambda: stage),
                                    get_stage_next_free_path=lambda stage, path, flag: path)
        pxr = types.SimpleNamespace(
            Gf=types.SimpleNamespace(Vec3d=lambda *v: tuple(v), Vec3f=lambda *v: tuple(v), Quatf=lambda w, xyz: (w, *xyz)),
            UsdGeom=types.SimpleNamespace(Xform=types.SimpleNamespace(Define=lambda stage, path: Xform())))
        modules = {'omni': types.ModuleType('omni'), 'omni.usd': usd, 'pxr': pxr,
                   'isaacsim': types.ModuleType('isaacsim'), 'isaacsim.sensors': types.ModuleType('isaacsim.sensors'),
                   'isaacsim.sensors.camera': types.ModuleType('isaacsim.sensors.camera'),
                   'isaacsim.sensors.camera.camera': types.SimpleNamespace(Camera=Camera)}
        modules['omni'].usd = usd
        rig = rig_module.RealSenseCamera('rig', {'model': 'd435', 'orientation': [0, 90, 0]})
        with patch.dict(sys.modules, modules):
            rig.initialize(types.SimpleNamespace(prim_path='/World/drone0'))
            self.assertIsNone(rig.update(State(), .04))
            rig.start()
            self.assertEqual(len(cameras), 3)
            for camera in cameras:
                np.testing.assert_array_equal(camera.orientation, [1, 0, 0, 0])
                self.assertEqual(camera.axes, 'world')
                self.assertEqual(camera.rate, 25)
                self.assertEqual(camera.clipping, (.01, 100))
                self.assertEqual(camera.calls, ['initialize', 'pause', 'detach:rgb'])
            data = rig.update(State(), .04)
            self.assertEqual(set(data['cameras']), {'left', 'right', 'color'})
            self.assertEqual(recorded['quaternion'][0], np.sqrt(.5))
            tick_rates = [v for k, v in recorded.items() if k.endswith('omni:sensor:tickRate')]
            self.assertEqual(tick_rates, [25, 25, 25])
            rig.stop()
            self.assertIsNone(rig.update(State(), .04))
            rig2 = rig_module.RealSenseCamera('python_rig', {'model': 'd435', 'ros_only': False})
            rig2.initialize(types.SimpleNamespace(prim_path='/World/drone0'))
            rig2.start()
            self.assertEqual(cameras[3].calls, ['initialize', 'depth'])
            self.assertEqual(cameras[4].calls, ['initialize'])
            self.assertEqual(cameras[5].calls, ['initialize', 'depth'])


class RosGraphTests(unittest.TestCase):
    def make(self, kind='realsense', **settings):
        self.edits = []
        self.removed = []
        self.tf_messages = []
        keys = types.SimpleNamespace(CREATE_NODES='nodes', CONNECT='connections', SET_VALUES='values')
        controller = types.SimpleNamespace(Keys=keys, edit=lambda path, edits: self.edits.append((path, edits)))
        stage = types.SimpleNamespace(GetPrimAtPath=lambda path: types.SimpleNamespace(IsValid=lambda: True),
                                      RemovePrim=lambda path: self.removed.append(path))
        outer = self
        class Broadcaster:
            def __init__(self, node): self.pub_tf = object()
            def sendTransform(self, transforms): outer.tf_messages.extend(transforms)
        modules = {
            'omni': types.ModuleType('omni'), 'omni.graph': types.ModuleType('omni.graph'),
            'omni.graph.core': types.SimpleNamespace(Controller=controller),
            'omni.usd': types.SimpleNamespace(get_context=lambda: types.SimpleNamespace(get_stage=lambda: stage)),
            'geometry_msgs': types.ModuleType('geometry_msgs'),
            'geometry_msgs.msg': types.SimpleNamespace(TransformStamped=message),
            'tf2_ros': types.ModuleType('tf2_ros'),
            'tf2_ros.static_transform_broadcaster': types.SimpleNamespace(StaticTransformBroadcaster=Broadcaster),
        }
        modules['omni'].graph = modules['omni.graph']
        modules['omni.graph'].core = modules['omni.graph.core']
        modules['omni'].usd = modules['omni.usd']
        c = cfg.normalize_config({'model': 'd455', **settings}, kind)
        data = {'camera_name': 'rig', 'stage_prim_path': '/World/drone0/body/rig',
                'frame_base': 'drone0_rig', 'parent_frame': 'drone0_base_link', 'config': c, 'kind': kind,
                'cameras': {n: types.SimpleNamespace(_render_product_path='/Render/' + n)
                            for n in cfg.stream_specs(c, kind)}}
        self.destroyed = []
        node = types.SimpleNamespace(destroy_publisher=lambda pub: self.destroyed.append(pub))
        with patch.dict(sys.modules, modules):
            publisher = publisher_module.CameraRigROS2Publisher(node, 'drone0', data)
            publisher.close()
        return dict(self.edits[0][1]['values'])

    def test_stereo_helper_has_both_products_and_shared_time_policy(self):
        values = self.make(pointcloud=True)
        self.assertEqual(values['StereoInfo.inputs:renderProductPathRight'], '/Render/right')
        self.assertEqual(values['StereoInfo.inputs:topicNameRight'], 'rig/right/camera_info')
        self.assertEqual(values['Depth.inputs:renderProductPath'], '/Render/left')
        self.assertEqual(values['AlignedDepth.inputs:renderProductPath'], '/Render/color')
        for key, value in values.items():
            if key.endswith('useSystemTime') or key.endswith('resetSimulationTimeOnStop'):
                self.assertFalse(value)
        self.assertEqual(self.removed, ['/World/drone0/body/rig/ROS2PublishRig'])
        self.assertEqual(len(self.destroyed), 1)

    def test_static_transforms_use_distinct_optical_frames_and_complete_batch(self):
        self.make()
        self.assertEqual(len(self.tf_messages), 5)
        self.assertEqual(self.tf_messages[0].header.frame_id, 'drone0_base_link')
        left, right = self.tf_messages[1:3]
        self.assertAlmostEqual(left.transform.translation.y - right.transform.translation.y, .095)
        q = left.transform.rotation
        rotation = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
        np.testing.assert_allclose(rotation, rig_module.OPTICAL_TO_FLU, atol=1e-12)

    def test_rgbd_has_no_stereo_helper(self):
        values = self.make(kind='rgbd', model='generic')
        self.assertFalse(any(key.startswith('StereoInfo.') for key in values))
        self.assertEqual(values['Depth.inputs:frameId'], 'drone0_rig_color_optical_frame')

    def test_graph_inputs_exist_in_installed_isaac_schema(self):
        location = os.environ.get('ISAACSIM_ROOT')
        if not location:
            self.skipTest('Set ISAACSIM_ROOT to check the installed 6.2 node schemas')
        self.make(pointcloud=True)
        edits = self.edits[0][1]
        node_types = dict(edits['nodes'])
        for key, value in edits['values']:
            node, attribute = key.split('.inputs:')
            basename = node_types[node].rsplit('.', 1)[-1]
            path = Path(location) / 'exts/isaacsim.ros2.nodes/isaacsim/ros2/nodes/nodes' / ('Ogn' + basename + '.ogn')
            schema = json.loads(path.read_text())[node_types[node]]['inputs']
            self.assertIn(attribute, schema)


class CalibrationExportTests(unittest.TestCase):
    def test_cli_output_is_readable_by_opencv(self):
        try:
            import cv2
        except ImportError:
            self.skipTest('OpenCV is required to verify OpenVINS FileStorage compatibility')
        import yaml
        world = {'drones': [{'model_name': 'drone0', 'payload': [
            {'model_type': 'realsense_camera', 'model_name': 'camera', 'config': {'model': 'd455'}}]}]}
        with tempfile.TemporaryDirectory() as directory:
            filename = Path(directory) / 'world.yaml'
            filename.write_text(yaml.safe_dump(world))
            result = subprocess.run([sys.executable, str(ROOT / 'tools/camera_rig_calibration.py'),
                '--world', str(filename)], check=True, capture_output=True, text=True)
        storage = cv2.FileStorage(result.stdout, cv2.FILE_STORAGE_READ | cv2.FILE_STORAGE_MEMORY)
        self.assertTrue(storage.isOpened())
        self.assertEqual(storage.getNode('cam0').getNode('T_imu_cam').size(), 4)
        self.assertEqual(storage.getNode('cam1').getNode('intrinsics').size(), 4)
        storage.release()

    def test_export_reconstructs_stereo_baseline_in_all_imu_axes(self):
        spec = importlib.util.spec_from_file_location('export', ROOT / 'tools/camera_rig_calibration.py')
        export = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(export)
        sensor = {'model_type': 'realsense_camera', 'model_name': 'rig', 'config': {
            'model': 'd455', 'position': [.3, .05, -.025], 'orientation': [25, 60, -10]}}
        for axes in ('frd', 'flu', 'rig'):
            c = export.calibration(sensor, axes)
            left = np.array(c['cam0']['T_imu_cam'])
            right = np.array(c['cam1']['T_imu_cam'])
            np.testing.assert_allclose(left[:3, :3].T @ (right[:3, 3] - left[:3, 3]), [.095, 0, 0], atol=1e-12)
            self.assertAlmostEqual(np.linalg.det(left[:3, :3]), 1.)


if __name__ == '__main__':
    unittest.main()
