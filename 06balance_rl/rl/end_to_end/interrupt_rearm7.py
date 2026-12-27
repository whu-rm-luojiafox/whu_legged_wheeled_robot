"""Physical-substep torque checks on interrupted V7 RISE and RIGHTING."""
import json
import numpy as np
from hashlib import sha256

from drive import ROOT
from check_rearm61 import tap
from train_rearm7 import source, branch
from rearm7 import rearm


def run(case, cut):
    s0 = source(case)
    s0.driver.rearm = rearm
    s = branch(s0)
    assert s.rearm7_tag != 'base'
    duration = len(s.path)
    before = min(duration-1, max(1,int(cut*duration)))
    for _ in range(before):
        s.tick()
    assert s.phase in ('RISE','RIGHTING') and s.op.enabled
    tap(s, 'R')
    observed = []
    advance=s.p.substep

    def record():
        advance()
        observed.append(s.p.d.actuator_force[:6].copy())
    s.p.substep=record
    for _ in range(25):
        u, on = s.tick()
        assert not on and s.phase=='OFF' and not s.op.enabled and s.path is None
        assert not s.button.down and not s.button.repeat and not s.motion
    peak=np.max(np.abs(observed),axis=0)
    assert len(observed)==400 and np.max(peak)<1e-8
    return dict(case=case, tag=s.rearm7_tag, active_ticks=before, ticks=duration,
                samples=len(observed),peak_torque_nm=peak.tolist())


if __name__=='__main__':
    rows=[run(cut_case,cut) for cut_case in (2,6,22,31) for cut in (.01,.5,.98)]
    digest=sha256((ROOT/'rl/end_to_end/rearm7.py').read_bytes()).hexdigest()
    out=ROOT/'results'/f'rearm7_interrupt_{digest[:10]}.json'
    with out.open('x') as f:
        json.dump(dict(rearm7_sha=digest,rows=rows),f,indent=2)
    print(out, len(rows), 'passed', sum(r['samples'] for r in rows), 'substeps')
