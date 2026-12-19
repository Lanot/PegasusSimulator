"""Factories for named camera payloads in native Pegasus vehicle YAML."""
from .parser import Parser


class GraphicalSensorParser(Parser):
    def parse(self, data_type, data_dict):
        from pegasus.simulator.logic.graphical_sensors import MonocularCamera, StereoCamera, RGBDCamera, RealSenseCamera
        classes = {'monocular_camera': MonocularCamera, 'stereo_camera': StereoCamera,
                   'rgbd_camera': RGBDCamera, 'realsense_camera': RealSenseCamera}
        if data_type not in classes:
            raise ValueError(f'Unsupported graphical sensor: {data_type}')
        return classes[data_type](data_dict.get('name', data_type), config=data_dict.get('config', {}))
