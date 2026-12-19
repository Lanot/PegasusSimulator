# Stereo and RGB-D cameras (Isaac Sim 6.2)

`StereoCamera`, `RGBDCamera`, and `RealSenseCamera` are compound Pegasus
graphical sensors. Existing `MonocularCamera` behavior is preserved.

```python
from pegasus.simulator.logic.graphical_sensors import RealSenseCamera

config.graphical_sensors.append(RealSenseCamera('camera', config={
    'model': 'd455',
    'position': [0.30, 0.05, -0.025],
    'orientation': [0.0, 90.0, 0.0],
    'frequency': 25,
    'resolution': [640, 480],
    'depth': True,
    'aligned_depth': True,
    'imu': {'enabled': True, 'frequency': 250},
}))
```

Native Pegasus vehicle YAML also accepts a list:

```yaml
graphical_sensors:
  - type: realsense_camera
    name: camera
    config:
      model: d455
      orientation: [0.0, 90.0, 0.0]
      frequency: 25
```

## Geometry and conventions

Mount `position` is in metres in the parent body's FLU axes. `orientation` is
intrinsic ZYX **[yaw, pitch, roll] in degrees**. The rig link is forward/left/up;
zero angles look forward and **+90 degrees pitch looks down**. These new classes
pass the correct wxyz order to Isaac's camera API. Do not copy the old monocular
camera's quaternion-order-dependent negative-pitch nadir setting.

The left camera is at rig `[0,+baseline/2,0]`; the right camera is at
`[0,-baseline/2,0]`. Their optical axes are right/down/forward. Thus the right
camera lies on optical +X, and its rectified `CameraInfo.P[3]` is `-fx*baseline`.
Both stereo views have equal resolution and intrinsics and zero distortion.

| `model` | Baseline | Rig IMU default |
| --- | ---: | --- |
| `generic` | 0.100 m | off |
| `d435` | 0.050 m | off |
| `d435i` | 0.050 m | on |
| `d455` | 0.095 m | on |

These are ideal nominal geometries, not physical factory calibrations. The
presets use nominal VGA/HD depth fields of view; arbitrary resolutions and RGB
optics are approximations. Override `intrinsics: [fx,fy,cx,cy]`,
`color_intrinsics`, `color_resolution`, `baseline`, and `color_position` when
matching a specific calibrated rig. The default color view is at the rig
centre; this is not a measured D400 factory RGB-to-depth offset.

Stereo images are rendered color views, not an active IR projector/radiometric
model. Depth is renderer-provided optical-Z depth (`32FC1`, metres), not depth
computed by a stereo matcher. There is no emulation of hardware depth noise,
minimum usable depth, rolling shutter, USB transport or RealSense firmware.
`aligned_depth_to_color` is a depth render from the color viewpoint; it does not
model the holes/occlusion errors of reprojecting left-camera depth into color.

## Streams and frames

For a rig named `camera` and backend namespace `drone0`:

| Topic suffix under `/drone0/camera/` | Enabled by |
| --- | --- |
| `left/image_raw`, `right/image_raw` | stereo/realsense rigs |
| `left/camera_info`, `right/camera_info` | stereo/realsense rigs |
| `color/image_raw`, `color/camera_info` | `color: true` |
| `depth/image_rect_raw`, `depth/camera_info` | `depth: true` |
| `aligned_depth_to_color/image_raw`, `aligned_depth_to_color/camera_info` | `aligned_depth: true` |
| `depth/points` | `pointcloud: true` (requires depth) |
| `imu` | `imu.enabled: true` |

Stereo `image_raw` topics use the physical simulated K. Isaac's paired camera
info helper supplies K/D and the stereo rectification R/P. Consumers requiring
the exact rectified projection must run `image_proc` rectification; native image
writers do not remap pixels to the P returned by `stereoRectify`. OpenVINS can
consume these raw views using the exported K, zero D and camera-to-IMU poses.

Unaligned depth and point clouds use the left optical frame, or the color optical
frame for single-view RGB-D. Aligned depth uses the color optical frame. Static
TF is published as a complete retained batch even if vehicle state publication
is disabled:

* `<prefix>_base_link` -> `<prefix>_<name>_link`: configured FLU mounting pose.
* Rig link -> left/right/color optical frames: view offsets plus optical rotation.
* Rig link -> `<prefix>_<name>_imu_frame`: optional IMU position, FLU axes.

`frame_prefix` defaults to the vehicle prim name. Override `parent_frame` if your
vehicle TF tree uses a different FLU base frame. These frames do not create a
world-to-vehicle transform; that remains the vehicle/estimator's responsibility.

All views use a common native sensor tick rate and simulation timestamps. Rate
must divide rendering frequency; the rig IMU rate should divide physics rate.
Restart estimators after a simulation clock reset. A runtime ROS smoke checker
in the Aerostack project verifies actual acquisition-stamp pairing after launch.

The optional IMU is a separate physical sensor using Pegasus's existing noise
model. It includes rig orientation and lever-arm velocity/acceleration and
publishes FLU vectors with orientation unavailable. It never replaces the
vehicle IMU supplied to MAVLink backends. Its noise is configurable through
`imu.gyroscope`/`imu.accelerometer`; defaults are Pegasus's simulated noise,
not claimed D435i/D455 hardware noise.

## Calibration export and tests

From the Pegasus repository, export a raw stereo calibration for the body-origin
PX4 FRD IMU (use `flu` for MAVROS, or `rig` for the optional rig-local IMU):

```bash
python3 tools/camera_rig_calibration.py \
  --world /path/to/project_pegasus_isaac_sim/config/camera_rig_world.yaml \
  --camera camera --imu-axes frd > /tmp/kalibr_imucam_chain.yaml
```

Configure OpenVINS with `use_stereo: true`, `max_cameras: 2`, and this generated
camera chain. Select the corresponding IMU topic/axes and matching noise model.
OpenVINS's standard MSCKF input uses stereo images and IMU; it does not directly
fuse the rendered depth image.

Offline tests require Python, NumPy, SciPy, and PyYAML, but do not start Kit:

```bash
ISAACSIM_ROOT=/path/to/IsaacSim-6.2.0 \
  python3 -m unittest discover -s tests -p test_camera_rigs.py -v
```

The optional `ISAACSIM_ROOT` check validates graph inputs against the installed
6.2 node schemas. Mocks cover graph construction and camera lifecycle; an actual
Isaac render/DDS run is still required to validate images and performance.

Sources: [D400 datasheet](https://realsenseai.com/wp-content/uploads/2025/08/Intel-RealSense-D400-Series-Datasheet-August-2025.pdf),
[Isaac Sim 6.2 camera publishing](https://docs.isaacsim.omniverse.nvidia.com/6.2.0/ros2_tutorials/advanced_sensors/tutorial_ros2_camera_publishing.html).
