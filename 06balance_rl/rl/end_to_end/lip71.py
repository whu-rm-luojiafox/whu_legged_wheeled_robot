"""Detect a mild loaded deceleration, before a full blockage. Experimental."""
from drive import R

def mild(p,d):
    gyro=p.d.sensor('chassis_gyro').data
    speed=p.d.qvel[p.qv[1::3]].mean()*R
    return (.8<d.speed<1.98 and d.height<.212 and d.speed-speed>.43 and
            .12<gyro[1]<.87 and abs(gyro[2])<1.0 and
            (d.axmin< -3. or p.d.sensor('chassis_accel').data[2]>11.5))


def pulse(u,k,amplitude,swing):
    if not 0<=k<5:return u
    strength=(1.,.8,.55,.32,.12)[k]
    out=u.copy()
    out[[0,3]]+=strength*(swing+amplitude)
    out[[2,5]]+=strength*(swing-amplitude)
    return out
