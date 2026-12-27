"""V7 simulation-only body-feedback restart path. No actuation or mode requests."""
from functools import lru_cache
from hashlib import sha256
import json

import numpy as np
from drive import ROOT
from recovery_search import interpolate
from rearm62 import rearm as previous

HIPS = np.array([0,2,3,5])


class FeedbackPath:
    """Indexable like the original Live path, updated from the current IMU."""
    def __init__(self, p, trajectory, gains, start):
        self.p = p
        self.plan = trajectory
        self.gains = gains
        self.start = start
        self.last = p.d.qpos[p.qp].copy()
        self.last[1::3] = 0.

    def __len__(self):
        return len(self.plan)

    def __getitem__(self, k):
        p = self.p
        u = self.plan[k].copy()
        x = float(p.d.xmat[p.base,6])
        rate = float(p.d.sensor('chassis_gyro').data[1])
        a,b,c,d = self.gains
        g = max(0., min(1., (k+1-self.start)/8.))
        if g:
            u[HIPS] += g * np.clip(a*x + b*rate,-.24,.24)
            u[1::3] += g * np.clip(c*x + d*rate,-8.,8.)
        u[HIPS] = self.last[HIPS]+np.clip(u[HIPS]-self.last[HIPS],-.16,.16)
        u[1::3] = self.last[1::3]+np.clip(u[1::3]-self.last[1::3],-3.,3.)
        self.last = u.copy()
        return u


def rise_path(p, params):
    points = np.asarray(params[:9]).reshape(3,3)
    return FeedbackPath(p, interpolate(p, points, [16,16,10]), params[9:], 0)


@lru_cache(None)
def parameters():
    raw = (ROOT/'runs/rearm7/frontfold.json').read_bytes()
    if sha256(raw).hexdigest() != '5d798420e48e73940604b05512215dd5d47210cdec8ce278da7f1053fbd0e752':
        raise ValueError('Unverified V7 rise feedback')
    data = np.asarray(json.loads(raw)['best']['param'], float)
    if data.shape != (13,) or not np.isfinite(data).all():
        raise ValueError('Invalid V7 rise feedback')
    return data


def roll(p, step):
    """Approach the existing V5 rollover with bounded measured-angle motion."""
    from tipped_recovery import POINTS, PERIODS
    from righting5 import _suffix
    goal = np.array([2.885,2.415]*2)
    distance = np.max(np.abs(p.d.qpos[p.qp[HIPS]] - goal))
    periods = [max(18, int(np.ceil(distance/step))), *PERIODS[1:]]
    return interpolate(p, list(POINTS[:4])+_suffix(), periods)


def rearm(s):
    """Hook for LandingDrive after the existing manual enable checks."""
    s.rearm7_tag = 'base'
    if (s.phase not in ('RISE','RIGHTING') or s.guard or not s.op.enabled
            or s.index or s.path is None):
        return False
    if previous(s):
        return True
    p = s.p
    x,y,z = p.d.xmat[p.base,6:9]
    q = p.d.qpos[p.qp[HIPS]].reshape(2,2)
    gyro = np.linalg.norm(p.d.sensor('chassis_gyro').data)
    if not np.isfinite([x,y,z,gyro,*q.ravel()]).all() or gyro>3.:
        return False
    if (s.kind=='normal' and s.phase=='RISE' and z>.76 and x<0. and abs(y)<.12
            and np.all((-2.3<q[:,0]) & (q[:,0]<-.35))
            and np.all((-.55<q[:,1]) & (q[:,1]<.65))):
        s.path = rise_path(p, parameters())
        s.rearm7_tag = 'fold_feedback'
        return True
    if s.phase!='RIGHTING' or s.recheck is None:
        return False
    spread = q[:,0]-q[:,1]
    if (s.kind=='rear' and x>.75 and abs(y)<.35 and q.max()<-2.4 and q.min()>-8.5
            and np.all((spread>-.15)&(spread<.6))):
        step = .14 if gyro<.35 else .10
    elif (s.kind=='right' and -.86<z<-.44 and y<-.59 and abs(x)<.31
            and np.all(np.abs(spread-.48)<.10) and q.min()>-4.8):
        step = .12 if q.max()<0. else .11
    else:
        return False
    path = roll(p, step)
    if len(path)>220:
        return False
    s.path = path
    s.recheck = len(path)+64
    s.rearm7_tag = 'roll_' + s.kind
    s.message('V7   |   simulated rollover, front support')
    return True
