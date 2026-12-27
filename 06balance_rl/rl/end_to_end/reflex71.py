"""Short, bounded corrections after a forward wheel impact; offline fitting is separate."""
import numpy as np
from drive import R


def impact(p, speed):
    pitch=p.d.sensor('chassis_gyro').data[1]
    wheels=p.d.qvel[p.qv[1::3]]*R
    return (pitch>1.2 and speed-wheels.mean()>.46 and
            min(wheels)>-.38 and max(wheels)<speed+.32)


def correct(u,params,k):
    if not 0<=k<7:return u
    a,b,w=params[0 if k<2 else 1 if k<4 else 2]
    return u+np.array([a+b,w,a-b]*2)
