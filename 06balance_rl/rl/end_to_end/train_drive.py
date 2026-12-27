"""PPO for DRIVE only. One immutable run directory for each ablation."""
import argparse, copy, json, time
import torch
from torch import nn
from drive import ROOT, SCHEMA, LEAK
from history_policy import Actor
from drive_env import DriveTask

T = 32
KEYS = ('reward','speed_mae','yaw_rate_mae','length_mae','sat','fall_per_step','impact_per_step')


def train(h,args):
    dest = ROOT/'runs'/args.tag/f'h{h}'
    dest.mkdir(parents=True,exist_ok=False)
    torch.manual_seed(args.seed)
    actor = Actor(h).cuda()
    frozen = copy.deepcopy(actor).requires_grad_(False)
    critic = nn.Sequential(nn.Linear(actor.width+15,96),nn.Tanh(),nn.Linear(96,64),nn.Tanh(),nn.Linear(64,1)).cuda()
    actor.export(dest/'init.onnx')
    opt = torch.optim.Adam([{'params':actor.net.parameters(),'lr':args.lr},
                            {'params':actor.est.parameters(),'lr':.001},
                            {'params':critic.parameters(),'lr':.002}])
    torch.manual_seed(args.seed)
    task = DriveTask(args.worlds,h)
    norm = actor.norm.clone()
    norm[-3:] = 1
    value = lambda x,p: critic(torch.cat((x*norm,p),1)).flatten()
    std = torch.tensor([.021,.033,.021]*2,device='cuda')
    logp = lambda mean,a: -.5*((mean-a)/std).square().sum(-1)
    (dest/'config.json').write_text(json.dumps(dict(vars(args),schema=SCHEMA,leak=LEAK,frames=h,device=torch.cuda.get_device_name(),horizon=T),indent=2))
    start = time.perf_counter()
    x,p = task.obs(0)
    for it in range(1,args.iters+1):
        batch = []
        with torch.no_grad():
            for _ in range(T):
                mu,_ = actor.predict(x)
                a = mu+torch.randn_like(mu)*std
                r,done,m = task.step(actor.targets(x,a))
                batch.append((x,p,a,logp(mu,a),value(x,p),r,done,m))
                x,p = task.obs(it)
            obs,priv,act,prob,val,r,done,metrics = (torch.stack(z) for z in zip(*batch))
            adv = torch.zeros_like(r)
            future,gae = value(x,p),0.
            for i in reversed(range(T)):
                mask = (~done[i])*.99
                gae = r[i]+mask*(future+.95*gae)-val[i]
                adv[i],future = gae,val[i]
            returns = (adv+val).flatten()
            adv = ((adv-adv.mean())/(adv.std()+1e-6)).flatten()
            obs,priv,act,prob = (b.flatten(0,1) for b in (obs,priv,act,prob))
            prior = frozen.predict(obs)[0]
        for _ in range(3):
            for j in torch.randperm(len(adv),device='cuda').chunk(4):
                pred,est = actor.predict(obs[j])
                diff = logp(pred,act[j])-prob[j]
                ratio = diff.exp()
                policy_loss = -torch.minimum(ratio*adv[j],ratio.clamp(.8,1.2)*adv[j]).mean()
                anchor = ((pred-prior[j])/std).square().mean()
                aux = (est-priv[j,:3]).square().mean()
                v_loss = nn.functional.smooth_l1_loss(value(obs[j],priv[j]),returns[j])
                opt.zero_grad(set_to_none=True)
                (policy_loss+.04*anchor+aux+v_loss).backward()
                for net in (actor.net,actor.est,critic):
                    nn.utils.clip_grad_norm_(net.parameters(),1.,error_if_nonfinite=True)
                opt.step()
        row = dict(zip(KEYS,metrics.mean((0,1)).tolist()))
        row.update(it=it,steps=it*T*args.worlds,seconds=round(time.perf_counter()-start,2),
                   aux_mse=aux.item(),anchor=anchor.item(),kl=(ratio-1-diff).mean().item())
        with (dest/'metrics.jsonl').open('a') as f:
            print(json.dumps(row,allow_nan=False),file=f)
        if it==1 or it%10==0 or it==args.iters:
            print(h,row,flush=True)
        if it%40==0 or it==args.iters:
            actor.export(dest/f'drive_{it}.onnx')
            torch.save(dict(actor=actor.state_dict(),critic=critic.state_dict(),optimizer=opt.state_dict(),
                            iteration=it,frames=h),dest/f'checkpoint_{it}.pt')


if __name__=='__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--frames',type=int,nargs='+',choices=(1,3,5),default=[5,3,1])
    parser.add_argument('--worlds',type=int,default=128)
    parser.add_argument('--iters',type=int,default=80)
    parser.add_argument('--seed',type=int,default=6106)
    parser.add_argument('--lr',type=float,default=.000012)
    parser.add_argument('--tag',required=True)
    args = parser.parse_args()
    for h in args.frames:
        train(h,args)
