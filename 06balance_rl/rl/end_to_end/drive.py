"""06 drive contract, NumPy only. Signed shaft coordinates match MJCF."""
from pathlib import Path
import math
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
DT, R = .020, .068
WIDTH, EXTRA = 25, 3
HEIGHT = .22
V_MAX, W_MAX = 2.2, 8.
HIPS = (0,2,3,5)
SCHEMA = 'drive06-v2'
LEAK = .025


def slew(value, target, low, high, step):
    current = np.float32(value)
    delta = np.float32(min(high,max(low,target))) - current
    return float(current + np.float32(min(step,max(-step,delta))))


def wrap(x):
    return math.atan2(math.sin(x), math.cos(x))


def selected():
    from hashlib import sha256
    import json
    spec = json.loads((ROOT/'rl/drive.json').read_text(encoding='utf8'))
    path = ROOT/spec['path']
    if sha256(path.read_bytes()).hexdigest()!=spec['sha256']:
        raise ValueError('Selected model checksum mismatch')
    return path


class Drive:
    """Input is the downstream reference from the motion manager."""
    def __init__(self, path):
        import onnxruntime as ort
        opt = ort.SessionOptions()
        opt.intra_op_num_threads = 1
        self.net = ort.InferenceSession(str(path), opt, providers=['CPUExecutionProvider'])
        width = self.net.get_inputs()[0].shape[1]
        self.h = (width - EXTRA)//WIDTH
        if self.h not in (1,3,5) or width != WIDTH*self.h + EXTRA or self.net.get_modelmeta().custom_metadata_map.get('schema') != SCHEMA:
            raise ValueError('Incompatible drive checkpoint')
        self.obs = np.empty(width, np.float32)
        self.frames = self.obs[:-EXTRA].reshape(self.h, WIDTH)
        self.clear()

    def clear(self, speed=0., height=.25):
        self.active = False
        self.start_speed, self.start_height = speed, height

    def encode(self, gyro, gravity, joints, rates, rotation, yaw, reference, applied=None):
        v,w,l = reference
        if not all(map(math.isfinite,(v,w,l,rotation,yaw))):
            self.clear()
            raise ValueError('Invalid motion reference or odometry')
        if not self.active:
            self.heading, self.ref = yaw, rotation
            self.speed, self.turn = self.start_speed, 0.
            self.height = self.start_height
        last = self.speed
        # Forget accumulated acceleration lag in motion. Preserve hold at rest.
        if last:
            self.ref += LEAK*(rotation-self.ref)
        # Float32 ramp arithmetic matches the MCU and Torch at the final stop tick.
        self.speed = slew(last, v, -V_MAX, V_MAX, .03)
        self.turn = slew(self.turn, w, -W_MAX, W_MAX, .08)
        self.height = slew(self.height, l, .17, .34, .0015)
        if not self.speed and (last or self.turn):
            self.ref = rotation
        self.ref += self.speed*DT/R
        self.heading = wrap(self.heading+self.turn*DT)
        if applied is None:
            applied = [joints[0],0.,joints[1],joints[2],0.,joints[3]]
        self.frames[:-1] = self.frames[1:]
        self.frames[-1] = [*gyro,*gravity,*joints,*rates,self.speed,self.turn,self.height,*applied]
        if not self.active:
            self.frames[:-1] = self.frames[-1]
        self.obs[-3:] = [(rotation-self.ref)*R, wrap(self.heading-yaw), float(self.speed==0. and self.turn==0.)]
        self.active = True
        if not np.isfinite(self.obs).all():
            self.clear()
            raise ValueError('Invalid drive sample')
        return self.obs

    def step(self, p, reference, previous=None, noise=None):
        d = p.d
        m = d.xmat[p.base]
        angles = d.qpos[p.qp]
        x = self.encode(d.sensor('chassis_gyro').data, [-m[6],m[8],m[7]], angles[list(HIPS)],
                        d.qvel[p.qv], angles[1::3].mean(), math.atan2(m[3],m[0]), reference, previous)
        if noise is not None:
            self.frames[-1,:16] += noise
            if previous is None:
                self.frames[:-1] = self.frames[-1]
        u = self.net.run(['motor_targets'], {'observation':x[None,:]})[0][0]
        if not np.isfinite(u).all():
            self.clear()
            raise ValueError('Invalid drive targets')
        return u
