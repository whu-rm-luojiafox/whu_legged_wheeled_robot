"""Bounded re-enable experiment for the eight-roller assembly only."""
import numpy as np
from recovery_search import interpolate
from tipped_recovery import POINTS, PERIODS


def attach(s):
    enable=s.enable
    def request():
        enable()
        if (s.phase!='RIGHTING' or not s.op.enabled or s.guard or s.index
                or s.recheck is None or s.path is None):
            return
        p=s.p
        x,y,z=p.d.xmat[p.base,6:9]
        q=p.d.qpos[p.qp].reshape(2,3)[:,(0,2)]
        gyro=p.d.sensor('chassis_gyro').data
        if not np.isfinite([*gyro,x,y,z,*q.flat]).all() or np.linalg.norm(gyro)>1.:
            return
        if not np.all(abs(q[:,0]-q[:,1]-.48)<.10):return
        a,b=q.mean(axis=1)
        high,low=(a,b) if y>0 else (b,a)
        side=(s.kind in ('rear','right','left') and .65<x<.85 and .50<abs(y)<.77
              and -.40<z<0. and .20<low<.65 and 1.8<high<2.5)
        inverted=(s.kind=='tipped' and z<-.92 and abs(x)<.14
                  and 1.8<a<2.55 and 1.8<b<2.55)
        if not (side or inverted):return
        # Preserve the measured-angle slew limits and the live 36 degree
        # abort. Return to closed-loop control 60 ms sooner on the last fold.
        s.path=interpolate(p,POINTS,PERIODS)[:-3]
        s.kind='tipped'
        s.recheck=len(s.path)+64
        s.rearm7_tag='roller10_side' if side else 'roller10_inverted'
        s.message('Simulation only   |   re-enable may load the chassis')
    s.enable=request
