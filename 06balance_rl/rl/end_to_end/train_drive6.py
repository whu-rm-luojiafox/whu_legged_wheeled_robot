"""MJLab + asymmetric PPO. Read H5 only, leave selection to the native checks."""
import argparse,json,time,re,hashlib
from pathlib import Path
import torch
from torch import nn
from rough6 import RoughTask,LEVELS
from driver6 import Driver6,BASE
from drive import ROOT,selected,SCHEMA

T=32
METRICS=('reward','speed_mae','length_mae','nonwheel','face','both','failed','crossed','reset','impulse','invalid')
def train(a):
    if not re.fullmatch('[A-Za-z0-9_-]+',a.tag):raise ValueError('Use a new plain run name')
    dest=ROOT/'runs'/a.tag
    dest.mkdir(exist_ok=False,parents=True)
    torch.manual_seed(a.seed)
    actor=Driver6().cuda()
    critic=nn.Sequential(nn.Linear(128+27,128),nn.ELU(),nn.Linear(128,96),nn.ELU(),nn.Linear(96,1)).cuda()
    opt=torch.optim.Adam([{'params':[p for p in actor.parameters() if p.requires_grad],'lr':a.lr},
                          {'params':critic.parameters(),'lr':.002}])
    if a.init:
        data=torch.load(ROOT/a.init,map_location='cuda',weights_only=True)
        actor.load_state_dict(data['actor'])
        critic.load_state_dict(data['critic'])
    parity=actor.export(dest/'init.onnx')
    cfg=dict(vars(a),levels_m=LEVELS[:-1]+(.03,) if a.stairs else LEVELS,frames=5,schema=SCHEMA,device=torch.cuda.get_device_name(),
             horizon=T,initial_parity=parity,base=hashlib.sha256(selected().read_bytes()).hexdigest(),
             pt=hashlib.sha256(BASE.read_bytes()).hexdigest())
    (dest/'config.json').write_text(json.dumps(cfg,indent=2))
    if a.focus:
        from focus6 import FocusTask
        task=FocusTask(a.n,a.curriculum,dest,stairs=a.stairs)
    else:
        task=RoughTask(a.n,a.curriculum,stairs=a.stairs)
    task.clean_landing=a.clean_landing
    norm=actor.norm
    value=lambda x,p:critic(torch.cat((x*norm,p),1)).flatten()
    std=torch.tensor([1.,1.,1.,.45,.45,.45],device='cuda')*a.std
    logp=lambda m,b:-.5*((b-m)/std).square().sum(-1)
    x,p=task.obs(0)
    start=time.perf_counter()
    for it in range(1,a.iters+1):
        rows=[]
        with torch.no_grad():
            for _ in range(T):
                mu,_=actor.distribution(x)
                action=mu+torch.randn_like(mu)*std
                gate=actor.gate(x)
                r,done,mt=task.step(actor.targets(x,action,gate))
                rows.append((x,p,action,logp(mu,action),gate[:,0],value(x,p),r,done,mt))
                x,p=task.obs(it)
            obs,priv,act,old,gate,v,r,done,mt=[torch.stack(z) for z in zip(*rows)]
            if mt[:,:,-1].mean()>.001 or not (torch.isfinite(obs).all() and
                    torch.isfinite(priv).all() and torch.isfinite(act).all() and torch.isfinite(r).all()):
                raise FloatingPointError(f'Invalid rollout at iteration {it}')
            next_v,gae=value(x,p),0.
            adv=torch.zeros_like(r)
            for i in reversed(range(T)):
                disc=(~done[i])*.99
                gae=r[i]+disc*(next_v+.95*gae)-v[i]
                adv[i],next_v=gae,v[i]
            returns=(adv+v).flatten()
            obs,priv,act,old,gate,adv=[b.flatten(0,1) for b in (obs,priv,act,old,gate,adv)]
            valid=gate>.001
            n=valid.float().sum().clamp_min(1)
            center=(adv*valid).sum()/n
            adv=(adv-center)/(((adv-center).square()*valid).sum()/n+1e-5).sqrt()
        for epoch in range(3):
            for idx in torch.randperm(len(adv),device='cuda').chunk(4):
                mean,est=actor.distribution(obs[idx])
                diff=(logp(mean,act[idx])-old[idx]).clamp(-16,12)
                ratio=diff.exp()
                active=valid[idx].float()
                den=active.sum().clamp_min(32.)
                surrogate=torch.minimum(ratio*adv[idx],ratio.clamp(.8,1.2)*adv[idx])
                policy=-(surrogate*active).sum()/den
                anchor=(mean.square().mean(1)*(1.+8.*priv[idx,21])).mean()
                vloss=nn.functional.smooth_l1_loss(value(obs[idx],priv[idx]),returns[idx])
                labels=priv[idx,-5:]
                aux=nn.functional.binary_cross_entropy_with_logits(est[:,:2],labels[:,:2])
                aux+=nn.functional.smooth_l1_loss(est[:,2:],labels[:,2:])
                opt.zero_grad(set_to_none=True)
                (policy+.04*anchor+vloss+.12*aux).backward()
                nn.utils.clip_grad_norm_(actor.parameters(),.8,error_if_nonfinite=True)
                nn.utils.clip_grad_norm_(critic.parameters(),2.,error_if_nonfinite=True)
                opt.step()
        row=dict(zip(METRICS,mt.mean((0,1)).tolist()))
        row.update(it=it,steps=it*T*a.n,sec=round(time.perf_counter()-start,2),
                   gate=gate.mean().item(),kl=((ratio-1-diff)*active).sum().item()/den.item(),
                   aux=aux.item(),policy=policy.item(),anchor=anchor.item())
        if it%a.save==0 or it==a.iters:
            row['onnx_error']=actor.export(dest/f'drive_{it}.onnx')
            torch.save(dict(actor=actor.state_dict(),critic=critic.state_dict(),optimizer=opt.state_dict(),
                            iteration=it,config=cfg),dest/f'checkpoint_{it}.pt')
        with (dest/'metrics.jsonl').open('a') as f:print(json.dumps(row,allow_nan=False),file=f)
        if it==1 or it%10==0 or it==a.iters:print(row,flush=True)
if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--tag',required=True)
    parser.add_argument('--n',type=int,default=384)
    parser.add_argument('--iters',type=int,default=160)
    parser.add_argument('--curriculum',type=int,default=80)
    parser.add_argument('--lr',type=float,default=.0006)
    parser.add_argument('--std',type=float,default=.22)
    parser.add_argument('--seed',type=int,default=60627)
    parser.add_argument('--save',type=int,default=40)
    parser.add_argument('--focus',action='store_true')
    parser.add_argument('--clean-landing',action='store_true',help='Require sustained clean support in the crossing reward')
    parser.add_argument('--stairs',action='store_true',help='Train 5 x 30 mm, favour 22 cm rolling starts')
    parser.add_argument('--init')
    train(parser.parse_args())
