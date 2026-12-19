"""Mount orientations shared by graphical sensors.

Configuration angles are intrinsic ZYX [yaw, pitch, roll] in degrees, relative
to the parent body frame. In an FLU body frame, positive pitch tilts +X down.
Isaac Sim Camera and USD Gf quaternion constructors require scalar first;
SciPy Rotation.as_quat() returns scalar last by default.
"""
import numpy as np
from scipy.spatial.transform import Rotation


def euler_zyx_to_quaternion_wxyz(orientation):
    """Convert mount [yaw, pitch, roll] degrees to Isaac/USD [w, x, y, z]."""
    angles = np.asarray(orientation, dtype=float)
    if angles.shape != (3,) or not np.all(np.isfinite(angles)):
        raise ValueError("orientation must contain three finite [yaw, pitch, roll] angles in degrees")

    q_xyzw = Rotation.from_euler("ZYX", angles, degrees=True).as_quat()

    return q_xyzw[[3, 0, 1, 2]]
