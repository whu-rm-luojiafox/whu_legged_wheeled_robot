"""Offline reconstruction of the V4 descent at 51.14 s (no jump request).

V4 did not save the drive history or odometry reference. Encode the five
preceding physical samples and infer the two missing reference errors from
the last historical H5 motor target before the unloading. Never use a later
command or a simulator state to correct the rollout after that point.
"""
import json, math
import numpy as np
from drive import ROOT, R
from replay5 import log, restore
from manual_live import ManualLive
from manual_v5 import ManualV5

def reconstruct(cls):
    rows=log('down')
    s=cls('F')
    p,d=s.p,s.driver
    end=163
    frames=[]
    for k in range(end-5,end):
        restore(s,'down',index=k)
        d.clear(2.,.18)
        d.step(p,(2.,0.,.18),p.d.ctrl[:6])
        frames.append(d.frames[-1].copy())
    d.frames[:]=frames
    rot=p.d.qpos[p.qp[1::3]].mean()
    m=p.d.xmat[p.base]
    yaw=math.atan2(m[3],m[0])
    row=rows[end]
    target=np.array(row['plant_state']['ctrl'][:6])
    def errors(v):
        d.obs[-3:-1]=v
        return d.net.run(['motor_targets'],{'observation':d.obs[None]})[0][0]-target
    v=np.array([-.25,0.])
    for step in [.01]*7+[.001]*4+[.0001]*4:
        jac=np.stack([(errors(v+h)-errors(v-h))/(2*step) for h in np.eye(2)*step],1)
        v-=np.clip(np.linalg.lstsq(jac,errors(v),rcond=None)[0],-.08,.08)
    err=np.max(np.abs(errors(v)))
    assert err<.001,err
    restore(s,'down',index=end)
    d.active=True
    d.speed,d.turn,d.height=2.,0.,.18
    d.ref=rot-v[0]/R
    d.heading=yaw+v[1]
    s.last_u=target.copy()
    s.event='BALANCED'
    s.op.length=.18
    return s,rows[end+1:],float(err)

def run(cls):
    s,rows,err=reconstruct(cls)
    hits=guard=drop=None
    worst=0.
    for row in rows:
        if '+R' in row['keys']:break
        for e in row['keys']:s.key(e[1:],e[0]=='+')
        s.tick()
        worst=max(worst,s.p.tilt())
        if not drop and getattr(s,'drop_count',0):drop=row['t']
        if not hits and s.footing.impact:hits=row['t']
        if not guard and s.guard:guard=row['t']
    return dict(version=cls.__name__,prev_ctrl_error=err,trigger=drop,first_hit=hits,
                peak_n=round(s.footing.worst,2),part=s.footing.name,guard=guard,
                max_tilt=round(worst,2),final_tilt=round(s.p.tilt(),2),phase=s.phase)
if __name__=='__main__':
    results=[run(c) for c in (ManualLive,ManualV5)]
    print(results)
    (ROOT/'results/descent_replay5.json').write_text(json.dumps(results,indent=1))
