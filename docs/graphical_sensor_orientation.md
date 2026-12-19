# Graphical sensor mount orientations

All graphical sensors take intrinsic ZYX `[yaw, pitch, roll]` angles in degrees,
relative to their parent body frame. With the Pegasus body frame FLU (+X forward,
+Y left, +Z up), positive pitch tilts the sensor forward axis toward the ground.
Vehicle attitude and any transformed parent still affect the world direction.

| `orientation` | Camera direction relative to a level body |
| --- | --- |
| `[0, 0, 0]` | Forward and level |
| `[0, 30, 0]` | Forward, 30 degrees downward |
| `[0, 45, 0]` | Forward, 45 degrees downward |
| `[0, 60, 0]` | Forward, 60 degrees downward |
| `[0, 90, 0]` | Straight down (nadir) |
| `[0, -30, 0]` | Forward, 30 degrees upward |
| `[0, -90, 0]` | Straight up |

Camera frames passed to `Camera.set_local_pose` explicitly use `camera_axes="world"`
(+X forward, +Z up). Isaac converts these into the underlying USD camera axes.
The stereo/RGB-D rig root uses the same mount rotation; each child camera is
identity in the rig frame using this camera convention. Optical ROS frames remain
right/down/forward. LiDAR uses its native scan geometry in the rotated sensor
frame; a rotary LiDAR is not a single forward-looking camera.

## Fix and compatibility

SciPy returns quaternions in `[x, y, z, w]` order by default. Isaac Camera and USD
Gf constructors take `[w, x, y, z]`. The shared helper explicitly reorders once.
It rejects inputs other than three finite angles.

- MonocularCamera previously passed xyzw directly to the wxyz API. Explicit
  configured orientations now have the intended rotation. The omitted-orientation
  default is now `[0, 0, 0]`; the old `[0, 0, 180]` default happened to compensate
  for the ordering error and is no longer needed.
- StereoCamera, RGBDCamera and RealSenseCamera already reordered correctly.
  Their rotations, child optical transforms and rig IMU/calibration conventions
  retain the same numerical meaning through the shared helper.
- Lidar already reordered correctly when constructing Gf.Quatd. It now uses the
  same helper and its resulting rotation is unchanged.
- GraphicalSensor has no pose conversion. Camera configuration geometry does not
  need a separate quaternion change. Image/depth generation and sensor timing are
  outside this orientation fix.

Existing explicit monocular camera settings that compensated for the bug must be
reviewed. An old `[0, -90, 0]` nadir setting should normally become `[0, 90, 0]`
for the intended FLU mount, but this also changes image roll relative to the old
buggy pose. Merely negating pitch does not preserve the full old rotation.
Restart Isaac Sim after applying the patch, verify raw views, and regenerate any
camera-IMU extrinsics (including OpenVINS T_imu_cam) whose physical mounting changed.
Topic names and sensor positions are not modified by this patch.

To preserve the EXACT old monocular pose instead of adopting the intended angles,
convert an old explicit configuration as follows (equivalent Euler angles at
90-degree pitch are non-unique, so SciPy may issue a gimbal-lock warning):

```python
import numpy as np
from scipy.spatial.transform import Rotation

old_angles = [0.0, -90.0, 0.0]
old_api_wxyz = Rotation.from_euler("ZYX", old_angles, degrees=True).as_quat()
# Reconstruct the rotation Isaac actually received under the old ordering bug.
old_rotation = Rotation.from_quat(np.asarray(old_api_wxyz)[[1, 2, 3, 0]])
new_angles = old_rotation.as_euler("ZYX", degrees=True)
print(new_angles.tolist())
```

This conversion applies only to the old MonocularCamera, not LiDAR or the new rigs.
If the physical pose is preserved exactly, extrinsics describing that actual pose
can be retained after verification.

## Verification

From the repository root, with NumPy and SciPy installed:

```bash
python3 -m unittest discover -s tests -p 'test_graphical_sensor_orientation.py' -v
```

The tests call the actual initialization code for monocular, stereo, RGB-D,
RealSense and LiDAR using mocked Isaac/USD entry points. They compare the
quaternions delivered to those APIs against independent ZYX rotation matrices,
including combined rotations, default pose and pitch at 0/30/45/60/90 degrees.
They also exercise validation and child-camera axes.

The prepared patch passed the full available offline suite (24 tests), including
existing calibration export, rig IMU, lifecycle, installed Isaac 6.2 graph schema
and rigid-cache tests. No live rendering or ROS/DDS acquisition was exercised.
