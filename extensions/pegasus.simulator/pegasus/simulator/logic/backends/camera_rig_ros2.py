"""Native Isaac Sim 6.2 ROS writers for a camera rig bundle."""
from scipy.spatial.transform import Rotation

from pegasus.simulator.logic.graphical_sensors.camera_rig import OPTICAL_TO_FLU
from pegasus.simulator.logic.graphical_sensors.camera_rig_config import stream_specs


class CameraRigROS2Publisher:
    def __init__(self, node, namespace, data):
        import omni.graph.core as og

        self.graph_path = data['stage_prim_path'] + '/ROS2PublishRig'
        self.signature = tuple((name, camera._render_product_path) for name, camera in data['cameras'].items())
        self._node = node
        cameras, c, name = data['cameras'], data['config'], data['camera_name']
        frame = lambda view: data['frame_base'] + '_' + view + '_optical_frame'
        nodes = [('Tick', 'omni.graph.action.OnPlaybackTick')]
        connections, values = [], []

        def helper(label, view, topic, output=None, stereo=False):
            node_type = 'ROS2CameraInfoHelper' if output is None else 'ROS2CameraHelper'
            nodes.append((label, 'isaacsim.ros2.bridge.' + node_type))
            connections.append(('Tick.outputs:tick', label + '.inputs:execIn'))
            attrs = {'renderProductPath': cameras[view]._render_product_path,
                     'nodeNamespace': namespace, 'frameId': frame(view), 'topicName': name + '/' + topic,
                     'useSystemTime': False, 'resetSimulationTimeOnStop': False, 'queueSize': 5}
            if output is not None:
                attrs['type'] = output
            if stereo:
                attrs.update(renderProductPathRight=cameras['right']._render_product_path,
                             frameIdRight=frame('right'), topicNameRight=name + '/right/camera_info')
            values.extend((label + '.inputs:' + key, value) for key, value in attrs.items())

        if 'left' in cameras:
            helper('LeftImage', 'left', 'left/image_raw', 'rgb')
            helper('RightImage', 'right', 'right/image_raw', 'rgb')
            # One paired helper computes the right P[3] = -fx * baseline and R/P.
            # Images are named image_raw: consumers requiring that exact rectified
            # projection must apply image_proc's R/P mapping (even with zero D).
            helper('StereoInfo', 'left', 'left/camera_info', stereo=True)
        if 'color' in cameras:
            helper('ColorImage', 'color', 'color/image_raw', 'rgb')
            helper('ColorInfo', 'color', 'color/camera_info')
        if c['depth']:
            primary = 'left' if 'left' in cameras else 'color'
            helper('Depth', primary, 'depth/image_rect_raw', 'depth')
            helper('DepthInfo', primary, 'depth/camera_info')
            if c['pointcloud']:
                helper('Points', primary, 'depth/points', 'depth_pcl')
        if c['aligned_depth']:
            # A depth render from the color view is exactly pixel-aligned to RGB.
            # This is ground-truth rendering, not hardware left-depth reprojection.
            helper('AlignedDepth', 'color', 'aligned_depth_to_color/image_raw', 'depth')
            helper('AlignedInfo', 'color', 'aligned_depth_to_color/camera_info')
        self.graph = og.Controller.edit(
            {'graph_path': self.graph_path, 'evaluator_name': 'execution'},
            {og.Controller.Keys.CREATE_NODES: nodes, og.Controller.Keys.CONNECT: connections,
             og.Controller.Keys.SET_VALUES: values})
        if c['publish_tf']:
            self._publish_transforms(data)

    def _publish_transforms(self, data):
        from geometry_msgs.msg import TransformStamped
        from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

        messages = []

        def transform(parent, child, position, rotation):
            msg = TransformStamped()  # Static transforms intentionally have zero time.
            msg.header.frame_id, msg.child_frame_id = parent, child
            msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = map(float, position)
            q = rotation.as_quat()
            msg.transform.rotation.x, msg.transform.rotation.y, msg.transform.rotation.z, msg.transform.rotation.w = map(float, q)
            messages.append(msg)

        c, base = data['config'], data['frame_base']
        transform(data['parent_frame'], base + '_link', c['position'],
                  Rotation.from_euler('ZYX', c['orientation'], degrees=True))
        optical = Rotation.from_matrix(OPTICAL_TO_FLU)
        for view, spec in stream_specs(c, data['kind']).items():
            transform(base + '_link', base + '_' + view + '_optical_frame', spec['position'], optical)
        if c['imu']['enabled']:
            transform(base + '_link', base + '_imu_frame', c['imu']['position'], Rotation.identity())
        self.tf = StaticTransformBroadcaster(self._node)
        # One complete batch is retained for late subscribers on /tf_static.
        self.tf.sendTransform(messages)

    def close(self):
        import omni.usd
        stage = omni.usd.get_context().get_stage()
        if stage and stage.GetPrimAtPath(self.graph_path).IsValid():
            stage.RemovePrim(self.graph_path)  # Releases the native helper writers.
        if getattr(self, 'tf', None) is not None:
            self._node.destroy_publisher(self.tf.pub_tf)
            self.tf = None
