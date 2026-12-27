"""Optional simulation-only unloaded-descent correction after ManualV5.drop_net.

No plant, contact, position, speed or terrain queries. Call once per control
tick after ManualV5 has advanced drop_index, e.g. at landing_correction entry.
"""
import math
import numpy as np


def extend_drop(driver, u, on):
    s = driver.owner
    k = s.drop_index - 1
    if (not on or not s.op.enabled or s.guard or s.phase != 'DRIVE' or s.motion
            or s.button.down or s.button.repeat or not 8 <= k < 13):
        driver.extend_active = False
        return u
    if k == 8:
        # The existing descent detector must have run for 160 ms. Check the
        # most recent five IMU samples for continued low vertical loading.
        z = [row[1] for row in s.recent_imu]
        driver.extend_active = (len(z) == 5 and all(math.isfinite(a) for a in z)
                                and max(z) < 8. and sum(z) < 17.5)
        # A long commanded leg leaves less travel. A large tilt often
        # follows a nose strike, where extending both legs can add rotation.
        if getattr(driver, 'limit_drop', False) and driver.extend_active:
            driver.extend_active = bool(s.op.height <= .26 and s.recent_imu[-1][0] > .985)
    if not getattr(driver, 'extend_active', False):
        return u
    # Symmetric bounded extension in shaft radians. Leave wheel targets intact.
    e = .25 if k < 10 else .12
    return u + np.array([e, 0., -e] * 2)
