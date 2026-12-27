"""Offline V6.2 action audit. Diagnostic contacts never enter the controller."""
from hashlib import sha256
from unittest.mock import patch
import json
import numpy as np
import mujoco as mj

from drive import ROOT
import probe_incident63 as saved
from explore62 import Preview62

TRACE=ROOT/'results/transition_review_1606882678c1.json'
DEST=ROOT/'results/review62_motion.json'
ROWS=json.loads(TRACE.read_bytes())
PRESS=next(i for i,r in enumerate(ROWS) if '+7' in r['keys'])

def replay(keep_w=False):
    with patch.object(saved,'rows',ROWS):
        s=saved.restore(PRESS-1)
    p=s.p
    events={}
    frames=[]
    initial=p.d.time
    peak=err=0.
    mismatches=0
    wheelids=list(map(int,p.wheel_geoms))
    force=np.zeros(6)
    free=0
    class Monitor:
        def observe(self,p):
            nonlocal free,peak
            ms=round((p.d.time-initial)*1000,4)
            bearing=0
            for k,c in enumerate(p.d.contact):
                a,b=map(int,c.geom)
                if b in p.surfaces:a,b=b,a
                if a not in p.surfaces or c.dist>0:continue
                mj.mj_contactForce(p.m,p.d,k,force)
                if force[0]<=1:continue
                item=dict(ms=ms,geom=p.m.geom(b).name or p.m.body(p.m.geom_bodyid[b]).name,
                          surface=p.m.geom(a).name,xyz=c.pos.round(5).tolist(),
                          abs_normal_z=round(abs(float(c.frame[2])),4),force=round(float(force[0]),2))
                if b in wheelids:
                    if abs(c.frame[2])>.8:bearing|=1<<wheelids.index(b)
                    if 'flight' in events:
                        events.setdefault('wheel_'+str(wheelids.index(b)),item)
                        if abs(c.frame[2])<.8:events.setdefault('wheel_edge',item)
                else:
                    events.setdefault('body',item)
                    peak=max(peak,float(force[0]))
            free=0 if bearing else free+1
            if free>=32:events.setdefault('flight',round(ms-31*p.m.opt.timestep*1000,4))
            if 'flight' in events and bearing==3:events.setdefault('both',ms)
    p.monitor=Monitor()
    for i,r in enumerate(ROWS[PRESS:]):
        if '+R' in r['keys']:break
        for event in r['keys']:
            if keep_w and event=='-W':continue
            s.key(event[1:],event[0]=='+')
        prev=s.last_u.copy()
        u,on=s.tick()
        if s.button.count:events.setdefault('launch',20*i)
        if s.driver.land_active:events.setdefault('residual',20*i)
        if s.phase=='LAND':events.setdefault('LAND',20*i)
        if s.support.landed:events.setdefault('estimated_landed',20*(i+1))
        if s.guard:events.setdefault('guard',20*(i+1))
        if s.event=='BALANCED':events.setdefault('balanced',20*(i+1))
        if s.event=='UNCONFIRMED':events.setdefault('unconfirmed',20*(i+1))
        err=max(err,float(abs(p.d.qpos[:3]-r['xyz']).max()))
        mismatches+=int(s.phase!=r['mode'] or s.guard!=r['guard'])
        diff=abs(u-prev)
        frames.append(dict(t_ms=i*20,phase=s.phase,event=s.event,guard=s.guard,keys=r['keys'] if not keep_w else None,
            target=u.tolist(),max_joint_target_delta_rad=round(float(max(diff[[0,2,3,5]])),5),
            max_wheel_target_delta_rad_s=round(float(max(diff[1::3])),5),
            landing_delta=s.driver.land_delta.tolist() if s.driver.land_active else None,
            drive_frames_distinct=len(np.unique(s.driver.frames,axis=0)) if s.driver.active else None,
            jump_frames_distinct=len(np.unique(s.residual.hist,axis=0)),
            tilt_deg=round(p.tilt(),3)))
    return dict(keep_w=keep_w,events=events,peak_nonwheel_n=round(peak,2),
                phase_guard_mismatches=mismatches,xyz_max_m=err,frames=frames)

if __name__=='__main__':
    base=replay()
    print(base['events'],base['peak_nonwheel_n'],base['xyz_max_m'],base['phase_guard_mismatches'],flush=True)
    assert not base['phase_guard_mismatches'] and base['xyz_max_m']<.00006
    held=replay(True)
    print(held['events'],held['peak_nonwheel_n'],flush=True)
    with DEST.open('x') as f:
        json.dump(dict(model_sha256=sha256(Preview62().model.read_bytes()).hexdigest(),
                  input_hash=sha256(TRACE.read_bytes()).hexdigest(),start_s=ROWS[PRESS-1]['t'],
                  note='Original and counterfactual holding W. Stop before user disable. Timings relative to 7, phases at command start, observations at tick end.',
                  recorded=base,held=held),f,indent=2,allow_nan=False)
