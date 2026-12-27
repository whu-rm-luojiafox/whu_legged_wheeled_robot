"""CPU pretraining for the V9 feedback actor. Teacher actions are confined to this file."""
import os
os.environ['CUDA_VISIBLE_DEVICES']='-1'
os.environ['OMP_NUM_THREADS']='1'
os.environ['OPENBLAS_NUM_THREADS']='1'
import argparse
import json
import time
import numpy as np
import torch
from torch import nn
torch.set_num_threads(1)
from climb9 import ROOT,features,attach,OFFSET,GAIN,predict,unpack,load
from fit_perch8 import restore,bank,targets
from check_drive6 import Score

def scenarios(n,seed):
    rng=np.random.default_rng(seed)
    for i in range(n):
        yield (int(rng.integers(101,64001)),[32,32,31,33][i%4],float(rng.uniform(2.35,3.16)),
               float(rng.uniform(.88,1.13)),float(rng.uniform(94.,106.)),
               0. if not i%3 else float(rng.uniform(-5.,5.)),bool(i%5==0))

def teacher(cases):
    config=json.loads((ROOT/'runs/perch8a/iter_21.json').read_bytes())
    demo=targets(np.array(config['best']))
    count=0
    for case in cases:
        s=restore(case)
        if s is None:continue
        x,y,h=[],[],[]
        def play(frame):
            k=len(x)
            x.append(frame)
            u=demo[min(k,len(demo)-1)]
            y.append((u.reshape(2,3)-OFFSET)/GAIN)
            h.append([float(k>=len(demo))]*2)
            return u,h[-1][0]
        a=attach(s,play)
        a.armed=True
        a.state='armed'
        for _ in range(len(demo)+1):
            s.tick()
            if s.guard or not a.armed:break
        if not x:continue
        count+=1
        yield np.array(x),np.array(y),np.array(h)
    print('teacher episodes',count,flush=True)

def actor():
    return nn.Sequential(nn.Linear(125,48),nn.Tanh(),nn.Linear(48,32),nn.Tanh(),nn.Linear(32,4))

def arrays(model):
    return tuple(p.detach().cpu().numpy().T.copy() for p in model.parameters())

def save(path,model):
    with path.open('xb') as f:
        np.savez(f,schema='climb9-proprio-v1',**dict(zip('abcdef',arrays(model))))

def clone(cases,out,steps):
    dataset=list(teacher(cases))
    x,y,h=[torch.tensor(np.concatenate(a),dtype=torch.float32).flatten(0,1) for a in zip(*dataset)]
    model=actor()
    opt=torch.optim.Adam(model.parameters(),lr=.004)
    bce=nn.BCEWithLogitsLoss(pos_weight=torch.tensor([16.]))
    for i in range(steps):
        z=model(x)
        mse=(((z[:,:3]-y)**2).mean(1)*(1.-h)).mean()
        loss=mse+.007*bce(z[:,3],h)
        opt.zero_grad()
        loss.backward()
        opt.step()
        if i%500==0:print('step',i,'loss',float(loss.detach()),flush=True)
    metrics=dict(samples=len(x)//2,episodes=len(dataset),steps=steps,mse=float(mse.detach()),
                 gate_acc=float(((z[:,3]>0)==(h>0)).float().mean()))
    save(out/'policy.npz',model)
    return metrics

def from_npz(path):
    net=actor()
    with torch.no_grad():
        for p,b in zip(net.parameters(),load(path)):
            p.copy_(torch.from_numpy(b.T))
    return net

def rollout(case,weights,rng,sigma,horizon=85,stop=None,frames=None):
    # Training only: restore an approach prefix. Independent checks always start at rest.
    s=restore(case)
    if s is None:return
    p=s.p
    sc=p.monitor=Score(p,'up10')
    s.footing.reset()
    s.button.reset()
    history=[]
    def sample(x):
        u,conf=predict(weights,x)
        if stop is not None:
            frames.append(x)
            conf=float(len(history)>=stop)
        if conf>.5:return u,conf
        y=((u.reshape(2,3)-OFFSET)/GAIN).astype(np.float32)
        y+=rng.normal(0.,sigma,size=(2,3)).astype(np.float32)
        privileged=[*p.d.qvel[:3],*p.d.xpos[p.wheels,2],min(p.d.xpos[p.wheels,0])-case[2],
                    float(sc.n>0),sc.peak/6000.,case[3],case[4]/100.]
        history.append([x,y,np.concatenate((x[0],privileged)),0.])
        return unpack(y),conf
    a=getattr(s,'perch',None)
    if a is None:a=attach(s,sample)
    a.actor=sample
    a.k=0
    a.armed=True
    a.state='armed'
    a.start=None
    speed=2.2 if case[-1] else 2.
    total=0.
    peak_tilt=0.
    for j in range(horizon):
        old_n,old_imp,old_peak=sc.n,sc.impulse,sc.peak
        s.tick()
        x=min(p.d.xpos[p.wheels,0])-case[2]
        tilt=p.tilt()
        peak_tilt=max(peak_tilt,tilt)
        dv=abs(p.d.qvel[0]-speed)
        reward=(-.015*(sc.n-old_n)-.018*(sc.impulse-old_imp)-.00027*(sc.peak-old_peak)
                -.008*max(0.,tilt-12.)-.014*dv+.07*np.clip(x*4,0.,1.))
        if not old_n and sc.n:reward-=2.
        if s.guard or j==horizon-1:
            stable=(not s.guard and x>.2 and tilt<6. and dv<.35 and sum(sc.support)>=192)
            reward+=(2. if x>.2 else -2.)+3.*stable+5.*(stable and not sc.n)
            reward-=5.*s.guard+.06*tilt+.4*dv+2.*(a.state=='aborted')
        if history:history[-1][3]+=reward
        total+=reward
        if s.guard:break
    if not history:return
    return history,dict(reward=float(total),contact_ms=sc.n*1.25,peak=sc.peak,
            crossed=float(x>.2),stable=float(stable),clean=float(stable and not sc.n),peak_tilt=float(peak_tilt))

def ppo(out,cases,a):
    rng=np.random.default_rng(a.seed+1)
    net=from_npz(source(a.pretrain))
    value=nn.Sequential(nn.Linear(135,48),nn.Tanh(),nn.Linear(48,1))
    pi_opt=torch.optim.Adam(net.parameters(),lr=a.lr)
    v_opt=torch.optim.Adam(value.parameters(),lr=.003)
    pool=[c for c in cases if bank(c) is not None]
    if not pool:raise RuntimeError('No valid curb approaches')
    print('bank',len(pool),'/',len(cases),flush=True)
    for it in range(a.iters):
        weights=arrays(net)
        episodes=[]
        sigma=.018*(1.-.5*it/a.iters)
        for i in rng.choice(len(pool),size=a.batch,replace=a.batch>len(pool)):
            run=rollout(pool[i],weights,rng,sigma,a.horizon)
            if run:episodes.append(run)
        if not episodes:raise RuntimeError('No climb rollouts')
        diag={k:np.mean([r[k] for _,r in episodes]) for k in episodes[0][1]}
        rows=[r for traj,_ in episodes for r in traj]
        x,y,z,reward=[torch.tensor(np.array(seq),dtype=torch.float32) for seq in zip(*rows)]
        def logp():
            mu=net(x)[:,:,:3].clamp(-1.12,1.1)
            return -.5*((y-mu)/sigma).square().sum((1,2))
        with torch.no_grad():
            old=logp()
            v=value(z).squeeze(-1)
            adv=torch.zeros_like(v)
            k=0
            for traj,_ in episodes:
                succ=gae=0.
                for i in range(k+len(traj)-1,k-1,-1):
                    gae=reward[i]+.99*succ-v[i]+.99*.97*gae
                    adv[i]=gae
                    succ=v[i]
                k+=len(traj)
            returns=adv+v
            adv=(adv-adv.mean())/(adv.std()+1e-6)
        for _ in range(8):
            vloss=(value(z).squeeze(-1)-returns).square().mean()
            v_opt.zero_grad()
            vloss.backward()
            v_opt.step()
        for _ in range(4):
            ratio=(logp()-old).exp()
            loss=-torch.minimum(ratio*adv,ratio.clamp(.82,1.18)*adv).mean()
            pi_opt.zero_grad()
            loss.backward()
            nn.utils.clip_grad_norm_(net.parameters(),1.)
            pi_opt.step()
        diag.update(iter=it+1,sigma=sigma,steps=len(x),episodes=len(episodes),
                vloss=float(vloss.detach()),loss=float(loss.detach()))
        print(it+1,'reward/clean/stable/ms',*[round(diag[k],3) for k in ('reward','clean','stable','contact_ms')],flush=True)
        with (out/'ppo.jsonl').open('a') as f:f.write(json.dumps(diag)+'\n')
        if (it+1)%8==0:save(out/f'iter_{it+1}.npz',net)
    save(out/'policy.npz',net)
    return dict(valid_bank=len(pool),algo='PPO',guide='init-only',batch=a.batch)

def source(name):
    f=ROOT/'runs'/name
    return f if f.suffix=='.npz' else f/'policy.npz'

def fit_gate(out,cases,a):
    # Offline counterfactual transitions. Distil the best tested return into
    # an observation-only release head; no stop indices in the exported actor.
    net=from_npz(source(a.pretrain))
    weights=arrays(net)
    rng=np.random.default_rng(a.seed)
    samples=[]
    choices=[]
    for case in cases:
        labels=[]
        frames=[]
        for k in (14,15,16,17,18):
            frames=[]
            result=rollout(case,weights,rng,0.,a.horizon,k,frames)
            if not result:break
            stats=result[1]
            if len(frames)>k:
                labels.append((stats['stable'],stats['reward'],k))
        if not labels or not max(labels)[0]:continue
        k=max(labels)[2]
        choices.append(k)
        samples.extend((x,float(i>=k)) for i,x in enumerate(frames))
    if len(choices)<3:raise RuntimeError('Too few stable examples')
    x,y=[torch.tensor(np.array(z),dtype=torch.float32) for z in zip(*samples)]
    frozen=net[:-1](x).detach().mean(1)
    head=nn.Linear(32,1)
    opt=torch.optim.Adam(head.parameters(),lr=.04)
    for _ in range(1200):
        logits=head(frozen).flatten()
        loss=nn.functional.binary_cross_entropy_with_logits(logits,y,weight=1+3*y)
        opt.zero_grad()
        loss.backward()
        opt.step()
    with torch.no_grad():
        net[-1].weight[3].copy_(head.weight[0])
        net[-1].bias[3].copy_(head.bias[0])
    save(out/'policy.npz',net)
    print('gate',choices,flush=True)
    return dict(algo='stop distillation',sampled_stops=choices,loss=float(loss.detach()))

if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--tag',default='climb9a')
    cli.add_argument('--steps',type=int,default=2000)
    cli.add_argument('--n',type=int,default=24)
    cli.add_argument('--seed',type=int,default=91873)
    cli.add_argument('--pretrain',default='')
    cli.add_argument('--gate',action='store_true')
    cli.add_argument('--iters',type=int,default=32)
    cli.add_argument('--horizon',type=int,default=85)
    cli.add_argument('--batch',type=int,default=16)
    cli.add_argument('--lr',type=float,default=4e-5)
    a=cli.parse_args()
    if not a.tag.isalnum() or not a.tag.startswith('climb9'):raise ValueError('invalid tag')
    out=ROOT/'runs'/a.tag
    out.mkdir(exist_ok=False)
    torch.manual_seed(a.seed)
    cases=list(scenarios(a.n,a.seed))
    start=time.perf_counter()
    metrics=(fit_gate(out,cases,a) if a.gate else
             ppo(out,cases,a) if a.pretrain else clone(cases,out,a.steps))
    metrics.update(elapsed_s=time.perf_counter()-start,cases=cases,config=vars(a))
    (out/'metrics.json').write_text(json.dumps(metrics,indent=2),encoding='utf-8')
    print(metrics['elapsed_s'],metrics.get('mse'),metrics.get('gate_acc'))
