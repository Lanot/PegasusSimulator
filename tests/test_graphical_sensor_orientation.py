"""Exercise actual sensor initialization at mocked Isaac/USD API boundaries.

Run with system Python, NumPy and SciPy; no running Kit application is needed.
"""
import importlib
import math
from pathlib import Path
import sys
import types
import unittest
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / 'extensions/pegasus.simulator/pegasus/simulator'


def expected_matrix(angles):
    yaw, pitch, roll = map(math.radians, angles)
    cy, sy, cp, sp, cr, sr = (math.cos(yaw), math.sin(yaw), math.cos(pitch),
                             math.sin(pitch), math.cos(roll), math.sin(roll))
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return rz @ ry @ rx


class OrientationTests(unittest.TestCase):
    def setUp(self):
        self.cameras, self.roots, self.commands = [], {}, []
        captured_cameras, captured_roots, captured_commands = self.cameras, self.roots, self.commands

        class Camera:
            def __init__(self, prim_path, **kwargs):
                self.prim_path = prim_path
                captured_cameras.append(self)
            def set_local_pose(self, translation, orientation, camera_axes=None):
                self.translation = np.array(translation)
                self.orientation = np.array(orientation)
                self.axes = camera_axes

        class Attribute:
            def __init__(self, record, name): self.record, self.name = record, name
            def Set(self, value): self.record[self.name] = value; return True

        class Xform:
            def __init__(self, record): self.record = record
            def AddTranslateOp(self): return Attribute(self.record, 'translation')
            def AddOrientOp(self): return Attribute(self.record, 'orientation')

        def define(stage, path):
            captured_roots[path] = {}
            return Xform(captured_roots[path])

        prim = types.SimpleNamespace(ApplyAPI=lambda name: True,
                                     GetAttribute=lambda name: Attribute({}, name))
        stage = types.SimpleNamespace(GetPrimAtPath=lambda path: prim)
        usd = types.ModuleType('omni.usd')
        usd.get_context = lambda: types.SimpleNamespace(get_stage=lambda: stage)
        usd.get_stage_next_free_path = lambda stage, path, flag: path
        commands = types.ModuleType('omni.kit.commands')
        def execute(name, **kwargs):
            captured_commands.append((name, kwargs))
            return True, prim
        commands.execute = execute
        gf = types.SimpleNamespace(Vec3d=lambda *xyz: tuple(xyz), Vec3f=lambda *xyz: tuple(xyz),
                                   Quatf=lambda w, xyz: (w, *xyz), Quatd=lambda *wxyz: tuple(wxyz))
        modules = {}
        for name, path in [('pegasus', PACKAGE.parent), ('pegasus.simulator', PACKAGE),
                           ('pegasus.simulator.logic', PACKAGE / 'logic'),
                           ('pegasus.simulator.logic.graphical_sensors', PACKAGE / 'logic/graphical_sensors')]:
            modules[name] = types.ModuleType(name)
            modules[name].__path__ = [str(path)]
        for name in ['omni', 'omni.kit', 'omni.replicator', 'omni.replicator.core',
                     'isaacsim', 'isaacsim.sensors', 'isaacsim.sensors.camera']:
            modules[name] = types.ModuleType(name)
        modules.update({'omni.usd': usd, 'omni.kit.commands': commands,
                        'pxr': types.SimpleNamespace(Gf=gf, UsdGeom=types.SimpleNamespace(
                            Xform=types.SimpleNamespace(Define=define))),
                        'isaacsim.sensors.camera.camera': types.SimpleNamespace(Camera=Camera),
                        'pegasus.simulator.logic.state': types.SimpleNamespace(State=object)})
        modules['omni'].usd = usd
        modules['omni'].kit = modules['omni.kit']
        modules['omni.kit'].commands = commands
        modules['omni'].replicator = modules['omni.replicator']
        modules['omni.replicator'].core = modules['omni.replicator.core']
        # Restore the caller's imported modules after each test (other offline tests
        # also construct package shells to avoid importing Kit).
        prefix = 'pegasus.simulator.logic.graphical_sensors'
        self.module_patch = patch.dict(sys.modules, modules)
        self.module_patch.start()
        self.addCleanup(self.module_patch.stop)
        for name in list(sys.modules):
            if name.startswith(prefix + '.'):
                del sys.modules[name]
        graph = importlib.import_module(prefix + '.graphical_sensor')
        modules[prefix].GraphicalSensor = graph.GraphicalSensor
        self.mono = importlib.import_module(prefix + '.monocular_camera').MonocularCamera
        self.lidar = importlib.import_module(prefix + '.lidar').Lidar
        self.rigs = importlib.import_module(prefix + '.camera_rig')
        self.vehicle = types.SimpleNamespace(prim_path='/World/drone0')

    def assert_rotation(self, wxyz, angles):
        q = np.asarray(wxyz)
        np.testing.assert_allclose(np.linalg.norm(q), 1., atol=1e-14)
        # Interpret exactly as Isaac/USD do, then compare with independent Euler matrices.
        actual = Rotation.from_quat(q[[1, 2, 3, 0]]).as_matrix()
        np.testing.assert_allclose(actual, expected_matrix(angles), atol=1e-14)

    def test_all_sensor_mounts_have_same_rotation(self):
        angles_list = [[0, 0, 0], [90, 0, 0], [0, 0, 90], [35, -17, 21]]
        angles_list += [[0, p, 0] for p in [30, 45, 60, 90, -30, -90]]
        for angles in angles_list:
            with self.subTest(angles=angles):
                camera = self.mono('mono', {'orientation': angles, 'position': [.3, .05, -.025]})
                camera.initialize(self.vehicle)
                self.assert_rotation(camera._camera.orientation, angles)
                self.assertEqual(camera._camera.axes, 'world')
                np.testing.assert_array_equal(camera._camera.translation, [.3, .05, -.025])
                lidar = self.lidar('lidar', {'orientation': angles,
                    'sensor_configuration': {'sensor_configuration': 'Example_Rotary'}})
                lidar.initialize(self.vehicle)
                name, kwargs = self.commands[-1]
                self.assertEqual(name, 'IsaacSensorCreateRtxLidar')
                self.assert_rotation(kwargs['orientation'], angles)
                for cls in [self.rigs.StereoCamera, self.rigs.RGBDCamera, self.rigs.RealSenseCamera]:
                    rig = cls('rig', {'orientation': angles, 'imu': {'enabled': False}})
                    rig.initialize(self.vehicle)
                    self.assert_rotation(self.roots[rig._stage_prim_path]['orientation'], angles)
                    for child in rig.cameras.values():
                        np.testing.assert_array_equal(child.orientation, [1., 0., 0., 0.])
                        self.assertEqual(child.axes, 'world')

    def test_monocular_default_is_forward_and_level(self):
        camera = self.mono('mono')
        camera.initialize(self.vehicle)
        np.testing.assert_allclose(camera._camera.orientation, [1., 0., 0., 0.], atol=1e-14)
        self.assertEqual(camera._camera.axes, 'world')

    def test_pitch_points_forward_and_down_in_flu(self):
        for pitch in [0, 30, 45, 60, 90]:
            camera = self.mono('mono', {'orientation': [0, pitch, 0]})
            camera.initialize(self.vehicle)
            q = camera._camera.orientation
            direction = Rotation.from_quat(q[[1, 2, 3, 0]]).apply([1, 0, 0])
            angle = math.radians(pitch)
            np.testing.assert_allclose(direction, [math.cos(angle), 0, -math.sin(angle)], atol=1e-14)

    def test_invalid_angles_fail_before_passing_quaternions_to_sdk(self):
        helper = importlib.import_module('pegasus.simulator.logic.graphical_sensors.sensor_orientation')
        for angles in [[0, 0], [0, 0, 0, 0], [[0, 0, 0]], [0, np.nan, 0], [0, 0, np.inf]]:
            with self.subTest(angles=angles), self.assertRaises(ValueError):
                helper.euler_zyx_to_quaternion_wxyz(angles)


if __name__ == '__main__':
    unittest.main()
