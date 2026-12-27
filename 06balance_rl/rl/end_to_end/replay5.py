"""V5 incident replay from the last full state PRECEDING a keypress. Offline metrics only."""
from functools import lru_cache
import json,math
import numpy as np
import mujoco as mj
from drive import ROOT
from manual_live import ManualLive
from check_manual_routes import speed

@lru_cache(None)
def log(name):
    return json.loads((ROOT/f'results/v5_cases/{name}.json').read_text(encoding='utf8'))

def restore(s,name,offset=(0.,0.),index=None):
    rows=log(name)
    i=index if index is not None else next(j for j,r in enumerate(rows) if '+7' in r['keys'])-1
    r=rows[i]
    p=s.p
    data=p.d
    a=r['plant_state']
    data.qpos[:]=a['qpos']
    data.qpos[:2]+=offset
    data.qvel[:]=a['qvel']
    data.ctrl[:]=a['ctrl']
    data.time=rows[i+1]['action_time'] if index is None else r['t']
    data.qacc_warmstart[:]=a['warmstart']
    p.envelope.update()
    mj.mj_forward(p.m,data)
    data.qacc_warmstart[:]=a['warmstart']
    s.op.speed=r['ref']
    s.op.length=s.op.height=r['height']
    s.op.turn=0.
    s.op.enabled=True
    s.op.stop()
    s.op.speed=r['ref']
    s.driver.clear()
    s.button.reset()
    s.cooldown=0
    s.support.reset()
    s.footing.reset()
    s.guard=s.motion=s.absorbing=s.pending_repeat=False
    s.tilt_ticks=s.since_launch=0
    s.phase='DRIVE'
    for key in r['held']:s.key(key)
    return rows[i+1:]

def incident(cls,name,offset=(0.,0.),extend=0):
    s=cls(log(name)[0]['course'])
    rows=restore(s,name,offset)
    trace=[]
    for j in range(len(rows)+extend):
        if j<len(rows):
            for edge in rows[j]['keys']:s.key(edge[1:],edge[0]=='+')
        s.tick()
        trace.append((s.phase,s.event,s.p.tilt(),s.guard,s.footing.frame_run,s.footing.name))
    return dict(phase=s.phase,event=s.event,max_tilt=round(max(a[2] for a in trace),2),
                end_tilt=round(s.p.tilt(),2),guard=s.guard,hit=any(a[4] for a in trace),
                peak_n=round(s.footing.worst,1),v=round(speed(s.p),3),righting=any(a[0]=='RIGHTING' for a in trace))

if __name__=='__main__':
    from manual_v5 import ManualV5
    report={}
    for name in ('nose','roll'):
        report[name]={}
        for c in (ManualLive,ManualV5):
            report[name][c.__name__]=incident(c,name,extend=330 if name=='roll' else 0)
            print(name,c.__name__,report[name][c.__name__])
    (ROOT/'results/incidents5.json').write_text(json.dumps(report,indent=2))
