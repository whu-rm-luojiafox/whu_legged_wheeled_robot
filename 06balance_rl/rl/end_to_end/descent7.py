"""Additional descent correction after 180 ms of passive drop recovery."""
from math import isfinite
import numpy as np


def direct_descent(s, u, enabled, k):
    """Never start a new action cycle. Return immediately on loss of enable."""
    if (not enabled or not s.op.enabled or s.guard or s.phase != 'DRIVE' or s.motion
            or s.button.down or s.button.repeat or not 9 <= k < 17):
        s.descent7_active = False
        return u

    if k == 9:
        history = s.recent_imu
        z = [v[1] for v in history]
        s.descent7_active = bool(len(z) == 5 and all(isfinite(a) for a in z)
                and max(z) < 10. and sum(z) < 20. and history[-1][0] > .985)

    if not getattr(s, 'descent7_active', False):
        return u
    c, e, w = s.descent7_params[(k-9)//2]
    return u + np.array((c+e, w, c-e) * 2)
