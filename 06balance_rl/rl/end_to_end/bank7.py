"""Launch state pairs for the V7 takeoff skill, collected by continuous driving."""
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
import numpy as np

from drive import ROOT, R
from explore62 import Preview62
from manual_prior import REST, RAMP, CRUISE

BANK = ROOT / 'runs/launch7_states.npz'


def approach(preview, h, ticks, boost, seed, moving=0):
    s = preview.controller('1', seed)
    s.op.length = h
    for j in range(-170, ticks):
        if j == 0:
            if boost:
                s.key('SHIFT')
            s.key('W')
        if moving and j == ticks - 11:
            s.key('X' if moving > 0 else 'C')
        s.tick()
    if moving:
        s.key('X' if moving > 0 else 'C', False)
    assert s.phase == 'DRIVE' and not s.guard
    return s


def sample(i):
    rng = np.random.default_rng(71304+i)
    preview = Preview62()
    group = i % 6
    boost = group in (3, 5)
    ticks = [0, int(rng.integers(29, 58)), int(rng.integers(54, 65)),
             int(rng.integers(35, 71)), int(rng.integers(100, 158)), int(rng.integers(115, 160))][group]
    seed = 8800 + i
    ref = approach(preview, .22, ticks, boost, seed)
    p = ref.p
    ref_u = ref.last_u.copy()
    ref_q, ref_v = p.d.qpos.copy(), p.d.qvel.copy()
    ref.key('7')
    path, trace = [], []
    for j in range(20):
        u, _ = ref.tick()
        if j == 0 and not ref.motion:
            return []
        path.append(u.copy())
        trace.append(np.r_[p.d.qpos[2], p.d.xmat[p.base,6], p.d.qvel[[0,2,4]],
                           p.d.qpos[p.qp].reshape(2,3).mean(0)[[0,2]],
                           p.d.qvel[p.qv].reshape(2,3).mean(0)])
    batches=[]
    for j in range(4):
        h = float([.17, .34, .20, .26, .30][i % 5]) if j == 0 else rng.uniform(.17, .34)
        s = approach(preview, h, ticks, boost, seed, int(rng.choice([-1,1])) if j==3 else 0)
        p=s.p
        batches.append(dict(q=p.d.qpos.copy(), v=p.d.qvel.copy(), last=s.last_u.copy(),
            history=s.driver.frames.copy(), speed=s.op.speed, mode=ref.mode, height=s.op.height,
            goal=s.command_input()[0], refq=ref_q, refv=ref_v, refu=ref_u,
            path=np.stack(path), target=np.stack(trace), ticks=ticks, seed=seed))
    return batches


if __name__ == '__main__':
    if BANK.exists(): raise FileExistsError(BANK)
    with ProcessPoolExecutor(4) as pool:
        rows = [r for batch in pool.map(sample,range(72)) for r in batch]
    np.savez(BANK, model=sha256(Preview62().model.read_bytes()).hexdigest(),
             **{k:np.stack([r[k] for r in rows]) for k in rows[0]})
    print(BANK, len(rows), np.bincount([r['mode'] for r in rows]))
