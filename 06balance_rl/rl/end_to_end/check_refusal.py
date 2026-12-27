"""Exercise refusal by keypress at the running Live boundary. No forced controller states.

A 'late' trial is deliberately inside the measured stop distance. Keep any
contact as a failure even if the robot manages to hold its balance afterward.
"""
from concurrent.futures import ProcessPoolExecutor

import json
import numpy as np
import mujoco as mj
from live_control import Live
from jump_terrain import survey
from drive import ROOT


class FaceProbe:
    """Supplement the normal chassis contact recorder with wheel/riser impacts."""
    def __init__(self,s):
        self.surfaces=s.footing.surfaces
        self.wheels=s.footing.wheels
        self.face=False
        p=s.p
        self.axis=p.d.xmat[p.base,[0,3]].copy()
        self.axis/=np.linalg.norm(self.axis)
        self.offset=max(p.d.xpos[p.wheels,:2]@self.axis)+.068+survey(p).gap
        self.force=np.empty(6)

    def observe(self,p):
        for i,c in enumerate(p.d.contact):
            a,b=c.geom
            if b in self.surfaces:a,b=b,a
            if a not in self.surfaces or b not in self.wheels or c.dist>0:continue
            # A sloping road grid can have lateral normals well before the riser.
            if abs(c.frame[2])>.65 or abs(c.frame[:2]@self.axis)<.45:continue
            if c.pos[:2]@self.axis<self.offset-.065:continue
            mj.mj_contactForce(p.m,p.d,i,self.force)
            if self.force[0]>1:self.face=True


def run(case):
    course,shift,at,trigger,interrupt=case
    s=Live(course)
    p,d=s.p,s.p.d
    s.key('W')
    if shift:s.key('SHIFT')
    if trigger=='height':s.key('X')
    for j in range(225):
        if trigger=='height' and j==7:s.key('X',False)
        if course=='F' and j<115:
            s.tick()
            continue
        r=survey(p)
        if r.gap<=at:break
        s.tick()
    else:raise RuntimeError(f'No obstacle on intended route {case}')
    probe=FaceProbe(s)
    assert p.monitor is None
    p.monitor=probe
    before=d.qpos.copy()
    if trigger=='steering':s.key('A')
    if trigger=='released':s.key('W',False)
    v=float(d.qvel[:2]@d.xmat[p.base,[0,3]])
    s.key('7')
    s.key('7',False)
    if trigger=='steering':s.key('A',False)
    assert np.array_equal(before,d.qpos)
    event=s.event
    gain=getattr(s,'stop_gain',None)
    peak=p.tilt()
    locked=s.forward_lock if trigger!='released' else not s.forward_lock
    had_brake=s.stop_tick is not None
    off=None
    body=False
    worst=0.
    part=''
    for i in range(145):
        if i==interrupt:
            was_braking=s.stop_tick is not None
            s.key('R')
            off=was_braking and s.phase=='OFF' and s.stop_tick is None and not s.forward_lock
            for _ in range(5):
                u,on=s.tick()
                off=off and not on and np.all(u==0) and np.all(p.d.actuator_force[:6]==0)
            break
        if trigger!='released' and i in (2,50,120):
            s.key('W')
            locked=locked and 'W' not in s.op.held and s.forward_lock
        s.tick()
        peak=max(peak,p.tilt())
        body |= s.footing.impact
        if s.footing.worst>worst:worst,part=s.footing.worst,s.footing.name
    speed=np.linalg.norm(d.qvel[:2])
    final=p.tilt()
    resumed=None
    if interrupt is None:
        if trigger!='released':s.key('W',False)
        s.key('W')
        s.tick()
        resumed=not s.forward_lock and 'W' in s.op.held and s.op.speed>0.
    stable=bool(peak<10 and final<5 and speed<.1)
    failed=[]
    if not had_brake:failed.append('no braking')
    if not locked:failed.append('W lock')
    if s.button.count:failed.append('launched')
    if body:failed.append('body contact')
    if probe.face:failed.append('riser strike')
    if interrupt is not None:
        if not off:failed.append('disable')
    else:
        if not resumed and not (s.guard and body):failed.append('restart')
        if not stable:failed.append('stability')
    return dict(course=course,shift=shift,trigger=trigger,at_m=at,gap_m=round(r.gap,4),
                frame=j,route=r.kind,actual_mps=round(v,4),event=event,
                gain=round(gain,4) if gain is not None else None,
                brake=had_brake,locked=bool(locked),guard=bool(s.guard),
                restarted=bool(resumed) if resumed is not None else None,
                interrupt=interrupt,disabled=bool(off) if off is not None else None,
                body=bool(body),face=probe.face,peak_point_N=round(worst,1),part=part,
                tilt_peak_deg=round(peak,3),tilt_final_deg=round(final,3),final_mps=round(float(speed),4),
                failures=failed,ok=not failed)


def cases():
    for shift in [False,True]:
        for c in ['F','9','J']:
            yield (c,shift,1.48,'wall' if c=='F' else 'steering',None)
            if c!='F':yield (c,shift,1.55,'released',None)
            yield (c,shift,.54,'late',None)
        yield ('T',shift,.94,'height',None)
        yield ('T',shift,.51,'late',None)
    for c,t in [('F',0),('9',8),('J',28),('T',5)]:
        yield (c,False,.94 if c=='T' else 1.48,
               {'F':'wall','T':'height'}.get(c,'steering'),t)


if __name__=='__main__':
    with ProcessPoolExecutor(max_workers=3) as pool:rows=list(pool.map(run,cases()))
    report=dict(passed=[r for r in rows if r['ok']],failed=[r for r in rows if not r['ok']])
    (ROOT/'results/check_refusal.json').write_text(json.dumps(report,indent=2,allow_nan=False),encoding='utf-8')
    for r in rows:
        print(*(r[k] for k in ('course','shift','trigger','gap_m','event','interrupt','tilt_peak_deg','final_mps','failures')))
    print(f"All {len(rows)}, clean {len(report['passed'])}, failed {len(report['failed'])}")
    assert all(r['ok'] for r in rows if r['trigger']!='late')
