"""Input and power regressions for centre and late-trigger 20 cm approaches."""
import json
import numpy as np
from live_control import Live,twin,SPAWNS
from drive import ROOT

def main():
    s=Live('T')
    s.key('W')
    for _ in range(61):s.tick()
    assert s.phase=='DRIVE' and s.jump_time is None
    p=s.p
    pre=p.d.qpos.copy()
    t=p.d.time
    s.key('7')
    assert s.phase=='ARMED' and np.array_equal(pre,p.d.qpos)
    s.tick()
    assert s.phase=='JUMP' and s.jump_time==t
    s.key('7')
    assert s.index==1
    s.key('R')
    assert s.phase=='OFF' and s.skill is None and s.p.monitor is None
    s=Live('T')
    s.key('W')
    s.key('7')
    s.key('W',False)
    assert s.event=='CANCELLED'
    s.key('7',False)
    s.key('W')
    s.key('7')
    s.key(' ')
    assert s.event=='CANCELLED' and not s.op.held
    s.key('W')
    for _ in range(63):s.tick()
    s.key('7')
    s.tick()
    assert s.phase=='DRIVE' and s.jump_time is None and s.event in ('UNSTABLE','TOO_LATE')
    old=SPAWNS['F']
    try:
        SPAWNS['F']=twin.SPAWN
        s=Live('F')
    finally:SPAWNS['F']=old
    s.key('W')
    s.key('7')
    samples=[]
    for k in range(240):
        if s.phase=='JUMP' and s.index==30:s.key('W',False)
        s.tick()
        if s.phase=='JUMP' and s.index>=23 and s.index%2:samples.append(s.skill.obs.copy())
    a=s.p.monitor
    assert len(samples)==14 and s.event=='TOP' and a.lower_ticks>=8 and not a.body and not a.face
    print('PASS T arm/cancel/late, R power off, F same controller, both landings')
    import torch
    from train_step import make_net
    head=make_net(40,3)
    policy=twin.selected_pair()[0]
    head.load_state_dict(torch.load(policy.with_suffix('.pt'),weights_only=True,map_location='cpu'))
    ref=head(torch.from_numpy(np.array(samples))).tanh().detach().numpy()
    pred=np.stack([s.skill.net.run(None,{'proprio':x[None,:]})[0][0] for x in samples])
    err=float(abs(pred-ref).max())
    print('14 rebound decisions, torch vs ONNX max abs',err)
    assert err<1e-5

if __name__=='__main__':main()
