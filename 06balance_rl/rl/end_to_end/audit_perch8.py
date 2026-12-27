"""Check F climb controls and replay operator commands without resetting the robot."""
import argparse
import json
import numpy as np
from explore_perch8 import PreviewPerch,ROOT
from check_drive6 import Score


def tap(s,key):
    s.key(key)
    s.key(key,False)


def no_jump(s):
    assert not s.button.down and not s.button.repeat and s.button.count==0
    assert s.phase not in ('PRELOAD','JUMP','LAND') and s.jump_time is None


def cancellation(view):
    s=view.controller('9',31)
    for _ in range(100):s.tick()
    # Test restoration of a user-selected length, not just the default.
    default=s.op.length
    s.key('X')
    for _ in range(16):s.tick()
    s.key('X',False)
    for _ in range(20):s.tick()
    before=float(s.op.length)
    assert before>default and before<.315
    tap(s,'-')
    s.tick()
    assert not s.perch.armed and s.op.length==before
    no_jump(s)
    tap(s,'F')
    assert s.perch.armed
    for _ in range(12):s.tick()
    assert s.op.height>before and s.perch.k==0
    tap(s,'-')
    assert s.perch.armed
    tap(s,'F')
    assert not s.perch.armed and np.isclose(s.op.length,before,atol=1e-6)
    for _ in range(60):
        s.tick()
        no_jump(s)
        assert not s.perch.armed and s.perch.k==0
    assert np.isclose(s.op.height,before,atol=1e-4)
    return dict(action='cancel_F',minus_ignored=True,previous_m=before,
                restored_m=float(s.op.height),jumps=s.button.count)


def trial(view,wait,rise,action):
    s=view.controller('9',31)
    p=s.p
    score=p.monitor=Score(p,'up10')
    edge=p.d.geom_xpos[p.step_id,0]-p.m.geom_size[p.step_id,0]
    for _ in range(wait):s.tick()
    tap(s,'F')
    assert s.perch.armed
    for _ in range(rise):s.tick()
    h=float(p.d.ten_length[:2].mean())
    no_jump(s)
    if action=='7':
        s.key('7')
        s.tick()
        s.key('7',False)
        assert not s.perch.armed and s.perch.k==0 and s.phase in ('PRELOAD','JUMP')
        return dict(action=action,phase=s.phase)
    s.key('W')
    if action=='release_W':
        for _ in range(35):s.tick()
        assert s.perch.armed and s.perch.k==0
        s.key('W',False)
        assert not s.perch.armed
        for _ in range(50):
            s.tick()
            assert not s.perch.armed and s.perch.k==0
            no_jump(s)
        return dict(action=action,armed=s.perch.armed,jumps=s.button.count,commands=s.perch.k)
    guard=False
    for _ in range(250):
        s.tick()
        guard|=s.guard
        if action=='R' and s.perch.k==4:
            tap(s,'R')
            assert not s.op.enabled and not s.perch.armed
            tap(s,'F')
            forces=[]
            original=p.substep
            def log():
                original()
                forces.append(float(abs(p.d.actuator_force[:6]).max()))
            p.substep=log
            for _ in range(25):s.tick()
            assert not s.op.enabled and not s.perch.armed and len(forces)==400 and max(forces)==0
            no_jump(s)
            return dict(action=action,phase=s.phase,off_peak_Nm=max(forces),substeps=len(forces))
    assert action=='W' and s.button.count==0
    return dict(action=action,wait=wait,rise=rise,length_m=round(h,4),guard=bool(guard),
                commands=s.perch.k,x_final=round(float(min(p.d.xpos[p.wheels,0])-edge),3),
                final_tilt_deg=round(p.tilt(),3),speed_mps=round(float(p.d.qvel[0]),3),
                support=sum(score.support)/240.,ms=score.n*1.25,peak_N=round(score.peak,2),
                reference=view.compare,parts=sorted(score.parts))

if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--tag',required=True)
    out=ROOT/f'results/perch8_{cli.parse_args().tag}.json'
    if out.exists():raise FileExistsError(out)
    view=PreviewPerch()
    r=[trial(view,a,b,'W') for a,b in [(0,160),(50,160),(100,140),(200,120),(200,200),(100,50)]]
    r.extend(trial(view,100,140,key) for key in ('R','7'))
    view.switch()
    r.append(trial(view,100,140,'W'))
    view.switch()
    r.extend([cancellation(view),trial(view,100,140,'release_W')])
    with out.open('x') as f:json.dump(r,f,allow_nan=False,indent=2)
    for x in r:print(x)
