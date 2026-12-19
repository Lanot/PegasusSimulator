"""Synchronized ideal stereo and RGB-D rigs for Isaac Sim 6.2."""
import numpy as np
from scipy.spatial.transform import Rotation

from .graphical_sensor import GraphicalSensor
from .camera_rig_config import normalize_config, stream_specs


# Optical axes (right, down, forward) expressed in rig FLU.
OPTICAL_TO_FLU = np.array([[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]])


class CameraRig(GraphicalSensor):
    kind = 'stereo'

    def __init__(self, camera_name='stereo', config=None):
        import re
        if not isinstance(camera_name, str) or not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*', camera_name):
            raise ValueError('camera_name must be a ROS/USD identifier')
        self.config = normalize_config(config, self.kind)
        super().__init__('CameraRig', self.config['frequency'])
        self.camera_name = camera_name
        self.cameras = {}
        self._state = {}
        self._ready = False
        self._stage_prim_path = ''
        self.physical_sensors = []
        if self.config['imu']['enabled']:
            from pegasus.simulator.logic.sensors.camera_imu import CameraIMU
            self.physical_sensors.append(CameraIMU(camera_name, self.config))

    def initialize(self, vehicle):
        import omni.usd
        from pxr import Gf, UsdGeom
        from isaacsim.sensors.camera.camera import Camera

        super().initialize(vehicle)
        stage = omni.usd.get_context().get_stage()
        self._stage_prim_path = omni.usd.get_stage_next_free_path(
            stage, vehicle.prim_path + '/body/' + self.camera_name, False)
        root = UsdGeom.Xform.Define(stage, self._stage_prim_path)
        root.AddTranslateOp().Set(Gf.Vec3d(*self.config['position']))
        q = Rotation.from_euler('ZYX', self.config['orientation'], degrees=True).as_quat()
        root.AddOrientOp().Set(Gf.Quatf(float(q[3]), Gf.Vec3f(*map(float, q[:3]))))
        prefix = self.config.get('frame_prefix', vehicle.prim_path.rsplit('/', 1)[-1])
        self._frame_base = prefix + '_' + self.camera_name
        self._parent_frame = self.config.get('parent_frame', prefix + '_base_link')
        for name, spec in stream_specs(self.config, self.kind).items():
            camera = Camera(prim_path=self._stage_prim_path + '/' + name,
                            frequency=self.config['frequency'], resolution=tuple(spec['resolution']))
            # Camera expects wxyz. Its 'world' camera convention is forward/left/up.
            camera.set_local_pose(np.array(spec['position']), np.array([1., 0., 0., 0.]), camera_axes='world')
            prim = stage.GetPrimAtPath(camera.prim_path)
            if not prim.ApplyAPI('OmniSensorAPI'):
                raise RuntimeError(f'Cannot apply OmniSensorAPI to {camera.prim_path}')
            if not prim.GetAttribute('omni:sensor:tickRate').Set(self.config['frequency']):
                raise RuntimeError(f'Cannot set tick rate on {camera.prim_path}')
            self.cameras[name] = camera

    def start(self):
        for name, spec in stream_specs(self.config, self.kind).items():
            camera = self.cameras[name]
            camera.initialize()
            camera.set_lens_distortion_model('OmniLensDistortionOpenCvPinholeAPI')
            camera.set_resolution(tuple(spec['resolution']), maintain_square_pixels=False)
            camera.set_clipping_range(*self.config['clipping_range'])
            fx, fy, cx, cy = spec['intrinsics']
            camera.set_opencv_pinhole_properties(cx=cx, cy=cy, fx=fx, fy=fy)
            camera.set_frequency(self.config['frequency'])
            if self.config['ros_only']:
                camera.pause()
                camera.detach_annotator('rgb')
            elif self.config['depth']:
                primary = 'left' if 'left' in self.cameras else 'color'
                if name == primary or (name == 'color' and self.config['aligned_depth']):
                    camera.add_distance_to_image_plane_to_frame()
        # Publish the bundle only after every view has a render product.
        self._ready = True
        self._first_update = True
        self._total_time = 0.

    def stop(self):
        self._ready = False
        for camera in self.cameras.values():
            camera.pause()

    def reset(self):
        self.stop()
        self._state = {}

    @property
    def state(self):
        return self._state

    @GraphicalSensor.update_at_rate
    def update(self, state, dt):
        if not self._ready:
            return None
        self._state = {
            'camera_name': self.camera_name, 'stage_prim_path': self._stage_prim_path,
            'cameras': self.cameras, 'config': self.config, 'kind': self.kind,
            'frame_base': self._frame_base, 'parent_frame': self._parent_frame,
        }
        return self._state


class StereoCamera(CameraRig):
    """Parallel left/right views, optionally color, depth and point cloud."""
    kind = 'stereo'


class RGBDCamera(CameraRig):
    """Co-located color and renderer-provided metric depth."""
    kind = 'rgbd'


class RealSenseCamera(CameraRig):
    """Nominal D435/D435i/D455 geometry with stereo, color, depth and optional IMU."""
    kind = 'realsense'
