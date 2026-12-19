"""Mounted rig IMU, including the velocity of its lever arm.

Unlike the autopilot IMU, this sensor publishes local rig FLU measurements under
a distinct CameraIMU type. MAVLink backends therefore cannot mistake it for the
vehicle's primary flight-control IMU.
"""
import numpy as np
from scipy.spatial.transform import Rotation

from .imu import IMU
from pegasus.simulator.logic.state import State


class CameraIMU(IMU):
    def __init__(self, camera_name, rig_config):
        self.camera_name = camera_name
        self.rig_config = rig_config
        c = rig_config['imu']
        super().__init__({'update_rate': c['frequency'],
                          'gyroscope': c.get('gyroscope', {}),
                          'accelerometer': c.get('accelerometer', {})})
        self._sensor_type = 'CameraIMU'
        self._body_from_rig = Rotation.from_euler('ZYX', rig_config['orientation'], degrees=True)
        self._offset = np.array(rig_config['position']) + self._body_from_rig.apply(c['position'])
        self._first_measurement = True

    def initialize(self, vehicle, origin_lat, origin_lon, origin_alt):
        super().initialize(vehicle, origin_lat, origin_lon, origin_alt)
        prefix = self.rig_config.get('frame_prefix', vehicle.prim_path.rsplit('/', 1)[-1])
        self.frame_id = prefix + '_' + self.camera_name + '_imu_frame'

    def start(self):
        self._first_measurement = True
        self._first_update = True
        self._total_time = 0.
        self._gyroscope_bias[:] = 0.
        self._accelerometer_bias[:] = 0.

    def update(self, state, dt):
        world_from_body = Rotation.from_quat(state.attitude)
        mounted = State()
        mounted.position = state.position + world_from_body.apply(self._offset)
        mounted.attitude = (world_from_body * self._body_from_rig).as_quat()
        mounted.linear_velocity = state.linear_velocity + world_from_body.apply(
            np.cross(state.angular_velocity, self._offset))
        mounted.angular_velocity = self._body_from_rig.inv().apply(state.angular_velocity)
        if self._first_measurement:
            self._prev_linear_velocity = mounted.linear_velocity.copy()
        elapsed = self._total_time + dt
        data = super().update(mounted, dt)
        if data is None:
            return None
        self._first_measurement = False
        # The reused Pegasus model emits FRD; the rig IMU is explicitly FLU.
        flip = np.array([1., -1., -1.])
        data['angular_velocity'] = np.asarray(data['angular_velocity']) * flip
        data['linear_acceleration'] = np.asarray(data['linear_acceleration']) * flip
        data['camera_name'] = self.camera_name
        data['frame_id'] = self.frame_id
        data['gyro_variance'] = self._gyroscope_noise_density ** 2 / elapsed
        data['accel_variance'] = self._accelerometer_noise_density ** 2 / elapsed
        return data
