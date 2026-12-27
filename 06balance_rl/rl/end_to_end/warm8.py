"""Pretrain the 128-input residual on rolling curbs before PPO. CPU and no selection changes."""
import argparse
import json
from unittest.mock import patch

import numpy as np
import torch
from check_climb71 import base,default,ROOT,ManualV7
from check_curb72 import candidate
from climb71 import coefficients
from reflex71 import impact,correct
from driver6 import Driver6

def samples(count):
    rng=np.random.default_rng(822551)
    rows=[]
    starts=0
    for j in range(count):
        h=(18,20,22,24,26,28,30,32)[j%8]
        cm=(4.,5.,5.,4.6,5.25)[j%5]
        c=dict(name='curb',seed=81000+j,ref_cm=h,edge_m=rng.uniform(2.15,2.39),
               yaw_deg=rng.uniform(-4,4),mu=rng.uniform(.88,1.10),gas_N=rng.uniform(95,105))
        with patch.object(base,'ManualV5',ManualV7),patch.dict(base.TERRAIN,{'curb':cm}):
            s=base.setup(c,default())
        drive=s.driver
        original=drive.step
        triggered=[]
        def step(p,reference,previous=None,noise=None):
            u=original(p,reference,previous,noise)
            if k<65 or not drive.using_trial:return u
            if not triggered and impact(p,drive.speed):triggered.append(k)
            i=k-triggered[0] if triggered else -1
            teacher=correct(u,candidate() if cm>=4.5 else coefficients('B'),i)
            if i>=0 or k%4==0:
                rows.append((drive.obs.copy(),teacher.copy(),i))
            return teacher
        drive.step=step
        for k in range(-110,147):
            if k==0:
                if j%3==1:s.key('SHIFT')
                s.key('W')
            s.tick()
            if s.guard or (triggered and k-triggered[0]>18):break
        starts+=bool(triggered)
    return rows,starts


if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--tag',required=True)
    cli.add_argument('--count',type=int,default=48)
    args=cli.parse_args()
    out=ROOT/'runs'/args.tag
    out.mkdir(exist_ok=False)
    torch.manual_seed(81273)
    torch.set_num_threads(1)
    a=Driver6()
    state=torch.load(ROOT/'runs/rough61_b/checkpoint_80.pt',map_location='cpu',weights_only=True)
    a.load_state_dict(state['actor'])
    rows,n=samples(args.count)
    x,y,t=[torch.tensor(np.array(v),dtype=torch.float32) for v in zip(*rows)]
    # Scale the residual, not the actuator envelope. No terrain inputs.
    a.mix.mul_(1.45)
    a.action.weight.data.div_(1.45)
    a.action.bias.data.div_(1.45)
    with torch.no_grad():
        y=y-a.base(x)
    w=torch.where((t>=0)&(t<7),3.,1.)
    scale=torch.tensor([1.,.028,1.]*2)
    opt=torch.optim.Adam([p for p in a.parameters() if p.requires_grad],lr=.002)
    for k in range(241):
        u=a.distribution(x)[0].tanh()@a.mix.T
        loss=((u-y).mul(scale).square().sum(1)*w).mean()
        if k==0:initial=float(loss.detach())
        opt.zero_grad(set_to_none=True)
        loss.backward()
        opt.step()
    meta=dict(episodes=args.count,triggers=n,samples=len(x),loss0=initial,loss1=float(loss.detach()))
    torch.save(dict(actor=a.state_dict(),critic=state['critic']),out/'seed.pt')
    (out/'fit.json').write_text(json.dumps(meta,indent=2))
    print(meta)
