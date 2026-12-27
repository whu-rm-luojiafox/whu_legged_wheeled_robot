"""Read-only audit of the live rebound decision in the T keyboard regression."""
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
import json
from unittest.mock import patch

import numpy as np
from chain5 import ChainMixin
from check_chain61 import run
from drive import ROOT, R
from explore62 import Preview62
from manual_prior import RAMP


def gates(s):
    """Explain existing gates only. Actual decision is always made by can_chain."""
    p = s.p
    m = p.d.xmat[p.base]
    g = p.d.sensor('chassis_gyro').data
    z = float(p.d.sensor('chassis_accel').data[2])
    q = p.d.qpos[p.qp].reshape(2, 3)
    dq = p.d.qvel[p.qv].reshape(2, 3)
    v = s.jump_speed
    rolling = dq[:, 1] * R / v if v else np.zeros(2)
    criteria = {
        'enabled': s.chain_enabled and not s.guard and s.op.enabled and not s.cooldown,
        'request': s.button.down and s.button.repeat and s.motion,
        'ramp': s.mode == RAMP,
        'speed_ref': 1.75 <= v <= 1.96,
        'keys': not s.op.spin and 'W' in s.op.held and not s.op.held.intersection('ADQESXC'),
        'estimated_support': not s.support.fault and s.support.landed and s.support.airborne,
        'wheel_ratio': .92 < rolling.min() and rolling.max() < 1.20,
        'tilt': m[8] > .996 and abs(m[7]) < .036,
        'gyro': abs(g[0]) < .70 and abs(g[1]) < 1.55 and abs(g[2]) < .60,
        'accel': 10. < z < 35.,
        'stroke': np.max(abs(q[:, 0] - q[:, 2] + 1.17)) < .10,
        'compression': np.max(abs(dq[:, 0] - dq[:, 2])) < 3.,
        'wheel_difference': abs(dq[0, 1] - dq[1, 1]) < 5.
    }
    return dict(failed=[k for k, ok in criteria.items() if not ok],
                ref_m_s=float(v), ratios=rolling.tolist(), accel_z=z,
                gyro=g.tolist(), mode=int(s.mode))


def audit(job):
    log = []
    original = ChainMixin.can_chain

    def trace(s):
        decision = original(s)
        if s.phase == 'JUMP' and s.index == 20 and s.button.count == 1:
            sample = gates(s)
            assert bool(decision) == (not sample['failed'])
            log.append(sample)
        return decision

    with patch.object(ChainMixin, 'can_chain', trace):
        row = run(job)
    row['checks'] = log
    return row


def stats(rows):
    return dict(n=len(rows), passed=sum(r['ok'] for r in rows),
                two=sum(len(r['starts']) == 2 for r in rows),
                body=sum(r['body'] for r in rows),
                face=sum(bool(r['face']) for r in rows),
                missing=sum(not r['checks'] for r in rows),
                veto=Counter(f for r in rows for k in r['checks'] for f in k['failed']))


if __name__ == '__main__':
    out = ROOT / 'results/review62_chain.json'
    if out.exists():
        raise FileExistsError(out)
    model = Preview62().model
    jobs = [(model, t, seed) for t in range(57, 68) for seed in range(81251, 81257)]
    with ProcessPoolExecutor(3) as pool:
        rows = list(pool.map(audit, jobs))
    summary = {str(t): stats([r for r in rows if r['w_to_7_s'] == t])
               for t in sorted(set(r['w_to_7_s'] for r in rows))}
    with out.open('x', encoding='utf-8') as f:
        json.dump(dict(sha256=sha256(model.read_bytes()).hexdigest(),
                       note='T centre, W and 7 released 0.66 s after 7. Veto flags overlap.',
                       total=stats(rows), by_press_s=summary, rows=rows), f,
                  allow_nan=False, indent=2)
    print(stats(rows), summary)
