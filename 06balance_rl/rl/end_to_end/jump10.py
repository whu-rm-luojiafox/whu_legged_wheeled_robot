"""V10 CPU trial, cruise-only airborne correction. Never starts jumps."""
import json
from pathlib import Path
import numpy as np
from manual_prior import CRUISE

LIMITS = np.array([.12, .235, 5.5])
SHAPE = (4, 3)


def validate(x):
    x = np.asarray(x, float)
    if (x.shape != SHAPE or not np.isfinite(x).all()
            or np.any(abs(x) > LIMITS + 1.e-8)):
        raise ValueError('Unexpected jump10 coefficients')
    return x.copy()


def load(path):
    return validate(json.loads(Path(path).read_bytes())['best'])


class AirTrim:
    def __init__(self, s, coeff):
        self.s, self.base = s, s.command
        self.coeff = validate(coeff)
        self.active = False
        self.count = 0
        self.delta = np.zeros(3)
        s.command = self.command

    def command(self):
        s = self.s
        u, enabled = self.base()
        self.active = False
        self.delta[:] = 0.
        if (not enabled or not s.op.enabled or s.phase != 'JUMP' or s.guard or
                s.severe or s.chain_active or s.absorbing or not s.motion or
                s.mode != CRUISE or s.stroke is not None or s.support.fault or
                not s.support.airborne or s.support.landed or s.impact_response):
            return u, enabled
        k = s.index - 1
        if k < 16 or k > 23:
            return u, enabled
        # Bias the existing feedback policy towards holding the tuck as the
        # legs begin to extend. Reduce that bias on early contact or rotation.
        p = s.p
        m = p.d.xmat[p.base]
        gyro = p.d.sensor('chassis_gyro').data
        z = p.d.sensor('chassis_accel').data[2]
        if (m[8] < .988 or abs(m[7]) > .055 or abs(gyro[1]) > 2. or
                abs(gyro[0]) > 1. or z > 11.):
            return u, enabled
        q = p.d.qpos[p.qp].reshape(2,3)
        tuck = (q[:,2] - q[:,0]).mean()
        extension = np.clip((tuck-.42)/.62, 0., 1.)
        pitch = -m[6] + .045*gyro[1]
        gate = np.clip(1.2 - 4.*abs(pitch), 0., 1.) * extension
        self.delta = self.coeff[(k-16)//2] * gate
        self.count += 1
        self.active = True
        c, e, w = self.delta
        return u + np.array((c+e,w,c-e)*2), enabled


def attach(s, coeff):
    if s.driver is not None and not hasattr(s, 'jump10'):
        s.jump10 = AirTrim(s, coeff)
    return s
