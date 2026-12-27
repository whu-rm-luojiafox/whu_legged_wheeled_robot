"""Replay the exact same nominal + perturbed traces for each history length."""
import json, sys
import numpy as np
import torch
from drive import Drive, ROOT, selected
from history_policy import Actor
from evaluate_drive import Arena, CASES, DEFAULT, NOISE
import mujoco as mj

def collect(stress):
    driver = Drive(selected())
    assert driver.h==5
    inputs,labels=[],[]
    rng = np.random.default_rng(1906)
    for j,case in enumerate(CASES):
        driver.clear()
        p = Arena(friction=.73 if stress else 1.,motors=DEFAULT)
        p.reset(seed=850+j)
        prev = None
        for i in range(345):
            if stress and i==103:
                p.d.qvel[:2] += [.13,.04]
            rate = p.d.qvel.copy()
            yaw = np.arctan2(p.d.xmat[p.base,3],p.d.xmat[p.base,0])
            cmd = CASES[case] if 25<=i<210 else (0.,0.,.22)
            u = driver.step(p,cmd,prev,rng.standard_normal(16)*NOISE if stress else None)
            inputs.append(driver.obs.copy())
            labels.append([rate[0]*np.cos(yaw)+rate[1]*np.sin(yaw),
                           -rate[0]*np.sin(yaw)+rate[1]*np.cos(yaw),rate[2]])
            if stress and i:
                for k in range(16):
                    p.d.ctrl[:6] = prev if k<4 else u
                    p.substep()
                mj.mj_forward(p.m,p.d)
            else:
                p.advance(u)
            prev = u
    return torch.tensor(np.stack(inputs)),torch.tensor(labels,dtype=torch.float32)


if __name__=='__main__':
    torch.set_num_threads(1)
    out = {}
    with torch.no_grad():
        for s in (False,True):
            x,label = collect(s)
            for h in (1,3,5):
                path=ROOT/'runs'/sys.argv[1]/f'h{h}'/f'checkpoint_{sys.argv[2]}.pt'
                actor=Actor(h)
                actor.load_state_dict(torch.load(path,map_location='cpu',weights_only=True)['actor'])
                obs=x[:,-actor.width:]
                a,vel=actor.predict(obs)
                y=actor.targets(obs,a)
                flat=obs.clone()
                flat[:,:-3]=obs[:,-28:-3].repeat(1,h)
                delta=(actor(flat)-y).abs()
                stats=dict(samples=len(x),rmse_xyz=(vel-label).square().mean(0).sqrt().tolist(),
                           mean_abs_hip_delta_rad=delta[:,[0,2,3,5]].mean().item(),
                           mean_abs_wheel_delta_rad_s=delta[:,[1,4]].mean().item())
                out[f'h{h}_'+('stress' if s else 'nominal')]=stats
    print(out)
    (ROOT/'results'/'history.json').write_text(json.dumps(out,indent=2))
