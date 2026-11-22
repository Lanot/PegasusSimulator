"""Exercise real Vehicle force/lifecycle methods with CPU doubles, without Kit."""
import ast
from pathlib import Path
import types
import unittest
from unittest.mock import Mock

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / 'extensions/pegasus.simulator/pegasus/simulator/logic/vehicles/vehicle.py'


class FakeRigidPrim:
    created = []

    def __init__(self, *, paths):
        self.path = paths
        self.valid = True
        self.calls = []
        self.created.append(self)

    def is_physics_tensor_entity_valid(self):
        return self.valid

    def apply_forces_and_torques_at_pos(self, **kwargs):
        self.calls.append(kwargs)


def vehicle_type():
    # Load only the production methods under test: importing the full module
    # requires a live Kit/PhysX session. Method bodies are compiled unchanged.
    tree = ast.parse(SOURCE.read_text())
    vehicle = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == 'Vehicle')
    methods = {'_get_rigid_body_prim', 'apply_force', 'apply_torque', '_on_sim_started', '_on_sim_stopped'}
    vehicle.body = [node for node in vehicle.body if isinstance(node, ast.FunctionDef) and node.name in methods]
    module = ast.Module(body=[vehicle], type_ignores=[])
    namespace = dict(np=np, RigidPrim=FakeRigidPrim)
    exec(compile(ast.fix_missing_locations(module), str(SOURCE), 'exec'), namespace)
    return namespace['Vehicle']


class RigidCacheTests(unittest.TestCase):
    def setUp(self):
        FakeRigidPrim.created = []
        self.Vehicle = vehicle_type()

    def make_vehicle(self, name):
        vehicle = self.Vehicle()
        vehicle._stage_prefix = name
        vehicle._rigid_body_prims = {}
        vehicle._body_rigid_prim = None
        vehicle._sim_running = False
        vehicle._sensors = [types.SimpleNamespace(start=Mock(), stop=Mock())]
        vehicle._graphical_sensors = []
        vehicle._backends = [types.SimpleNamespace(start=Mock(), stop=Mock())]
        vehicle.start, vehicle.stop = Mock(), Mock()
        vehicle._on_sim_started()
        return vehicle

    def test_repeated_rotor_forces_create_only_four_wrappers(self):
        vehicle = self.make_vehicle('/World/drone0')
        for step in range(250):
            for rotor in range(4):
                vehicle.apply_force([0, 0, step + rotor], pos=[rotor, 0, 0], body_part=f'/rotor{rotor}')
        # One body wrapper plus four rotor wrappers, instead of 1001 wrappers.
        self.assertEqual(len(FakeRigidPrim.created), 5)
        for rotor in range(4):
            wrapper = vehicle._rigid_body_prims[f'/rotor{rotor}']
            self.assertEqual(len(wrapper.calls), 250)
            np.testing.assert_allclose(wrapper.calls[0]['forces'], [[0, 0, rotor]])
            np.testing.assert_allclose(wrapper.calls[-1]['forces'], [[0, 0, 249 + rotor]])
            np.testing.assert_allclose(wrapper.calls[-1]['positions'], [[rotor, 0, 0]])
            self.assertEqual(wrapper.calls[-1]['forces'].dtype, np.float32)
            self.assertTrue(wrapper.calls[-1]['local_frame'])

    def test_force_and_torque_share_a_part_wrapper_without_cross_vehicle_reuse(self):
        first = self.make_vehicle('/World/drone0')
        second = self.make_vehicle('/World/drone1')
        first.apply_force([1, 2, 3], body_part='/rotor0')
        first.apply_torque([4, 5, 6], body_part='/rotor0')
        second.apply_force([7, 8, 9], body_part='/rotor0')
        self.assertEqual(len(FakeRigidPrim.created), 4)
        self.assertIsNot(first._rigid_body_prims['/rotor0'], second._rigid_body_prims['/rotor0'])
        self.assertEqual(first._rigid_body_prims['/rotor0'].path, '/World/drone0/rotor0')
        np.testing.assert_allclose(first._rigid_body_prims['/rotor0'].calls[-1]['torques'], [[4, 5, 6]])
        first.apply_force([1, 2, 3])
        first.apply_torque([4, 5, 6])
        self.assertEqual(len(FakeRigidPrim.created), 4)
        self.assertEqual(len(first._body_rigid_prim.calls), 2)

    def test_stop_and_restart_recreate_views_and_stopped_calls_do_nothing(self):
        vehicle = self.make_vehicle('/World/drone0')
        vehicle.apply_force([0, 0, 1], body_part='/rotor0')
        old = vehicle._rigid_body_prims['/rotor0']
        vehicle._on_sim_stopped()
        self.assertEqual(vehicle._rigid_body_prims, {})
        self.assertIsNone(vehicle._body_rigid_prim)
        vehicle.apply_force([0, 0, 2], body_part='/rotor0')
        self.assertEqual(len(FakeRigidPrim.created), 2)
        vehicle._on_sim_started()
        vehicle.apply_force([0, 0, 3], body_part='/rotor0')
        self.assertIsNot(vehicle._rigid_body_prims['/rotor0'], old)
        self.assertEqual(len(FakeRigidPrim.created), 4)
        vehicle._body_rigid_prim.valid = False
        vehicle.apply_force([0, 0, 4], body_part='/rotor1')
        vehicle.apply_torque([0, 0, 4], body_part='/rotor1')
        self.assertNotIn('/rotor1', vehicle._rigid_body_prims)
