"""Shorten the cruise extension on a loaded, nose-up landing (simulation only)."""
from drive import R
from manual_prior import CRUISE, LAUNCH


def early_handoff(s):
    """Use the existing LAND controller. Never force fresh support or re-arm."""
    if (s.stroke is None or s.phase != 'JUMP' or s.mode != CRUISE
            or not s.motion or not s.op.enabled or s.guard or s.chain_active
            or s.absorbing or s.button.count != 1 or not 19 <= s.index <= LAUNCH - 6
            or s.support.fault or not s.support.airborne or not s.support.landed):
        return False
    p = s.p
    m = p.d.xmat[p.base]
    roll, pitch, yaw = p.d.sensor('chassis_gyro').data
    z = p.d.sensor('chassis_accel').data[2]
    left, right = p.d.qvel[p.qv[1::3]] * R
    # Only interrupt when at least 120 ms of extension remain.
    # A latched landing alone is not evidence of current load. Require a
    # continuing upward impulse, forward wheel speeds and little asymmetry.
    if (m[8] > .97 and m[6] > .10 and abs(m[7]) < .05
            and abs(roll) < .8 and pitch < -.8 and abs(yaw) < .6
            and 11. < z < 45. and left > 0. and right > 0. and abs(left-right) < .65):
        s.index = LAUNCH
        return True
    return False
