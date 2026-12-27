"""Offline F incident. Replay the user's original keys from the last DRIVE snapshot."""
import json
from unittest.mock import patch
import numpy as np
from drive import ROOT
from manual_v5 import ManualV5
from drive6_runtime import trial_drive
import replay5

LOG=ROOT/'results/incident61_F.json'

def restore(model,dx=0.,dy=0.):
    rows=json.loads(LOG.read_bytes())
    i=next(i for i,r in enumerate(rows) if '+7' in r['keys'])-1
    b=rows[i]['drive_state']
    s=ManualV5(rows[i]['course'],seed=31)
    s.driver=trial_drive(s,model)
    with patch.object(replay5,'log',lambda _:rows):
        todo=replay5.restore(s,'F',(dx,dy))
    d=s.driver
    d.frames[:]=b['frames']
    d.active=True
    s.last_u=np.asarray(b['applied'])
    for key in ('ref','speed','turn','height','heading'):
        setattr(d,key,b[key])
        setattr(s.op,key,b[key])
    s.op.target_heading=b['heading']
    s.op.length=b['length']
    s.unloaded=b['unloaded']
    s.drop_delay=b['drop_delay']
    return s,todo

def evaluate(model,dx=0.,dy=0.,hook=None):
    s,todo=restore(model,dx,dy)
    events={}
    worst=tilt=xyz_error=0.
    prev=''
    for j,r in enumerate(todo):
        if '+R' in r['keys']:break
        for edge in r['keys']:s.key(edge[1:],edge[0]=='+')
        if hook:hook(s)
        s.tick()
        if s.phase!=prev:events.setdefault(s.phase,r['t'])
        prev=s.phase
        if s.support.landed:events.setdefault('touchdown',r['t'])
        if s.footing.worst:events.setdefault('body',r['t'])
        if s.guard:events.setdefault('guard',r['t'])
        tilt=max(tilt,s.p.tilt())
        worst=max(worst,s.footing.worst)
        xyz_error=max(xyz_error,float(abs(s.p.d.qpos[:3]-r['xyz']).max()))
    return dict(dx=dx,dy=dy,events=events,peak_n=round(float(worst),1),
                peak_tilt=round(float(tilt),3),end_tilt=round(float(s.p.tilt()),3),
                xyz_deviation_m=xyz_error,phase=s.phase,guard=bool(s.guard))

if __name__=='__main__':
    from explore6 import Preview
    model=Preview().model
    out=evaluate(model)
    print(out)
    (ROOT/'results/incident61_replay.json').write_text(json.dumps(out,indent=2))
