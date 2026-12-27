"""Feedback for the transition out of acceleration on a level 20 cm approach.
Only IMU, encoders and command history determine the bounded correction.
The simulated terrain check in ramp() selects this skill outside the actor.
"""
import numpy as np
from drive import R

def state(s):
    p=s.p
    return (float(p.d.xmat[p.base,6]),float(p.d.sensor('chassis_gyro').data[1]),
            float(R*p.d.qvel[p.qv[1::3]].mean()-s.op.speed))


def ramp(s):
    op,p=s.op,s.p
    return (s.route is not None and s.route.kind=='step' and abs(s.route.rise-.20)<.005
            and abs(s.route.slope)<.006 and s.route.skew<.04 and 'SHIFT' in op.held and 'W' in op.held and not op.spin
            and not op.held.intersection(('S','A','D','Q','E','X','C'))
            and abs(op.turn)<.015 and abs(op.speed-2.2)<.005 and abs(op.height-.22)<.002
            and abs(op.length-.22)<.002 and abs(p.d.xmat[p.base,7])<.005
            and abs(p.d.sensor('chassis_gyro').data[0])<.10)


def defer(s):
    m,g,d=state(s)
    return ramp(s) and .030<m<.045 and -.035<g<.045 and -.20<d<.045


def trim(s):
    m,g,d=state(s)
    if not (ramp(s) and .001<m<.014 and .040<g<.085 and .040<d<.110):
        return 0.
    return float(np.clip(3.50+100.*(m-.007),3.7,4.1))
