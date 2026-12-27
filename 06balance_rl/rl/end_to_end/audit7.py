"""Operator and OFF regressions on the selected V7 preview."""
from hashlib import sha256
import json
from tempfile import TemporaryDirectory
from pathlib import Path
from unittest.mock import patch
import numpy as np

import check_handoff6 as controls
from explore7 import Preview7, Trace7
from drive import ROOT


def test(s, height, ticks, release, off=None, adjust=None):
    s.op.length=height
    for j in range(-170,ticks):
        if j==0:s.key('W')
        if adjust and j==ticks-20:s.key(adjust)
        s.tick()
    op_at_press=(s.op.height,s.op.length)
    s.key('7')
    times=[]
    guards=[]
    recovered=[]
    peak=0.
    force=[]
    if adjust:s.key(adjust,False)
    for j in range(off+25 if off is not None else 260):
        if j==release:s.key('7',False)
        if j==off:
            s.key('R')
            s.key('R',False)
            original=s.p.substep

            def measure():
                original()
                force.append(float(np.max(abs(s.p.d.actuator_force[:6]))))
            s.p.substep=measure
        old=s.event
        _,enabled=s.tick()
        if off is not None and j>=off:
            assert not enabled and not s.motion and not s.button.down and not s.button.repeat
            assert s.phase=='OFF' and s.stroke is None
            continue
        if s.button.count>len(times):
            assert not times or j<release
            times.append(j)
        if s.event=='BALANCED' and old!='BALANCED':recovered.append(j)
        if s.guard:guards.append(j)
        peak=max(peak,float(s.footing.worst))
    if off is not None:
        assert len(force)==400 and max(force)<1.e-8
    return dict(h=height,drive_ticks=ticks,off=off,adjust=adjust,release=release,at_press=op_at_press,
                starts=times,balanced=recovered,guard=bool(guards),body=peak>1.,
                off_peak_nm=max(force,default=0.),off_substeps=len(force))


def check():
    # Only this historical diagnostic requires the local incident capture.
    import probe_incident63 as incidents
    v=Preview7()
    assert v.model==v.baseline.model
    with patch.object(controls,'scene',lambda model,ticks,course='1': scene(v,course,ticks)):
        jumps=[controls.jump(v.model,*item) for item in [
            ('tap_still',0,1),('tap_accel',36,1),('tap_cruise',150,1),
            ('release_W',150,1,1,6),('release_air',61,15),('hold_still',0,130,3),
            ('hold_moving',150,130,3),('double',61,33,2,33,'T')]]
    print('baseline presses',[(r['label'],r['ok'],r['fail']) for r in jumps],flush=True)
    cases=[]
    for h in (.17,.26,.34):
        for t in (0,46,118):
            for release in (2,115):
                cases.append(test(v.controller('1',6201),h,t,release))
    for h,key in [(.18,'X'),(.23,'X'),(.28,'C'),(.34,'C')]:
        for t in (0,46,118):
            cases.append(test(v.controller('1',6202),h,t,2,adjust=key))
    cases.append(test(v.controller('1',6201),.34,46,165))
    for off in (1,6,14,21,30,45):
        cases.append(test(v.controller('1',6203),.34,46,99,off))
    with patch.object(incidents,'Preview62',Preview7):
        replay=incidents.run('base')
    with TemporaryDirectory() as tmp:
        trace=Trace7(Path(tmp))
        s=scene(v,'1',105)
        s.op.length=.30
        for i in range(-85,137):
            if i in (0,2):
                s.key('7',i==0)
                trace.key('7',i==0)
            s.tick()
            trace.frame(s)
        trace.flush()
        raw=json.loads((Path(tmp)/'last_jump.json').read_bytes())
        assert any(r['v7']['correction'] is not None for r in raw)
    v.switch()
    assert v.controller('1',31).version=='preview62'
    return dict(actor=sha256(v.actor.read_bytes()).hexdigest(),jumps=jumps,extra=cases,incident=replay)


def scene(v,course,ticks):
    s=v.controller(course,31)
    s.configure_drive()
    for _ in range(65):s.tick()
    if ticks:s.key('W')
    for _ in range(ticks):s.tick()
    return s


if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser()
    parser.add_argument('--tag',required=True)
    out=ROOT/f'results/audit7_{parser.parse_args().tag}.json'
    if out.exists():raise FileExistsError(out)
    r=check()
    with out.open('x') as f:json.dump(r,f,indent=2,allow_nan=False,default=float)
    print('failures',[(x['h'],x['drive_ticks'],x['adjust'],x['starts'],x['body']) for x in r['extra']
                      if x['off'] is None and (x['guard'] or x['body'] or not x['balanced'])])
    print(r['incident']['events'],r['incident']['contact'])
