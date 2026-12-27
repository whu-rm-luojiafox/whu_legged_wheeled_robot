"""Native MuJoCo righting trial for two settled, over-centre poses.

This is a bounded open-loop prefix for the Live balance handoff. It has no
permission to actuate hardware. The simulation bears weight on a thin front
projection during rollover. Its stiffness and strength remain unverified.
"""
import numpy as np
from recovery_search import interpolate

# Common hip angle, half-separation (rad), wheel velocity (rad/s). Start
# from measured encoders with the existing 0.16 rad per 20 ms slew bound.
# First reconcile unequal left/right extension, then load progressively.
# Bring the wheels back underneath without wrapping a hip through 2*pi.
POINTS = (
    (2.65, .235, 0.),
    (3.08, .235, 0.),
    (3.72, .22, 0.),
    (4.108, .21, 0.),
    (2.55, .124, .53),
    (1.183, .073, -3.21),
    (.569, -.25, -2.91),
    (.13, -.625, -1.455),
    (.15, -.594, 0.),
)
PERIODS = (18, 30, 19, 13, 12, 12, 9, 9, 8)


def path_for(p, kind):
    """Return None outside the tested poses. Check IMU and both leg angles."""
    x, y, z = p.d.xmat[p.base, 6:9]
    hips = p.d.qpos[p.qp].reshape(2, 3)[:, (0, 2)]
    if not (np.isfinite(hips).all() and np.linalg.norm(p.d.sensor('chassis_gyro').data) <= 1.):
        return None
    left, right = hips.mean(axis=1)
    extended = np.all(np.abs(hips[:,0] - hips[:,1] - .48) < .10)
    inverted = (kind == 'inverted' and z < -.92 and abs(x) < .14 and
                1.8 < left < 2.55 and 1.8 < right < 2.55)
    side = (kind == 'right' and -.78 < z < -.58 and y < -.60 and
            -.4 < x < .05 and 1.25 < left < 2.2 and 2.20 < right < 4.95)
    if extended and (inverted or side):
        return interpolate(p, POINTS, PERIODS)
    return None
