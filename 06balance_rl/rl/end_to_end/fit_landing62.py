"""Fit bounded late-contact priors before fine tuning. No surface data at execution."""
import json,time
from train_landing62 import LandingTask,ROOT,torch,cuda,make_net,SPAN,WIDTH,START,GAIN
from land_features62 import mix

class LateTask(LandingTask):
    lower=True
    def apply(self,k,a):
        if k<3:return super().apply(k,torch.zeros_like(a))
        if k<9:
            u=torch.stack(mix(self.param[:,k-3].T),1)
            self.delta+=u
        return super().apply(k,a)

@torch.no_grad()
def fit():
    torch.manual_seed(625684)
    population,worlds=80,12
    out=ROOT/'runs/land62_fit'
    out.mkdir(exist_ok=False)
    env=LateTask(population*worlds)
    actor=make_net(WIDTH,6).cuda().eval()
    actor.load_state_dict(torch.load(ROOT/'runs/land62_a/step_100.pt',map_location='cuda',weights_only=True))
    scale=cuda([.24,.24,10.,.10,.1,5.])
    mean=torch.zeros((6,6),device='cuda')
    dev=torch.ones_like(mean)*.51
    t0=time.perf_counter()
    for i in range(27):
        params=(mean+torch.randn(population,6,6,device='cuda')*dev).clamp(-1,1)
        params[0]=mean
        env.param=(params*scale).repeat_interleave(worlds,dim=0)
        env.initialize(i)
        # Common randomized worlds per population. Keep the actions different.
        w=env.w
        for t in (w.data.qpos,w.data.qvel,env.hist,env.prev,env.speed,env.mode,env.plan,env.z,
                  env.goal,env.friction,env.spring,env.derate,env.delay,env.release,env.steer):
            t[:]=t[:worlds].clone().repeat(population,*([1]*(len(t.shape)-1)))
        env.model.geom_friction[:,:,0]=env.friction[:,None]
        env.model.actuator_biasprm[:,6:8,0]=100*env.spring[:,None]
        w.data.ctrl[:,:6]=env.prev
        w.sim.forward()
        score=0.
        for k in range(SPAN):
            x,_=env.state(k)
            score+=env.apply(k,actor(x))
        success=env.metrics[:,0].reshape(population,worlds).mean(1)
        scores=score.reshape(population,worlds).clamp(-160,100).mean(1)
        scores+=85*success-4*params.square().sum((1,2))-6*params.diff(dim=1).square().sum((1,2))
        if not torch.isfinite(scores).all():raise ArithmeticError('Invalid CEM')
        top=scores.topk(10).indices
        elite=params[top]
        mean=mean.lerp(elite.mean(0),.72)
        dev=dev.lerp(elite.std(0),.61).clamp_min(.082)
        row=dict(iteration=i,sec=round(time.perf_counter()-t0,2),proxy=float(success[0]),best=float(success[top[0]]),
                 score=float(scores[0]),params=(mean*scale).tolist())
        print(i,row['sec'],row['proxy'],row['best'],row['score'],flush=True)
        with (out/'metrics.jsonl').open('a') as fp:print(json.dumps(row),file=fp)
    (out/'prior.json').write_text(json.dumps(row,indent=2))
if __name__=='__main__':fit()
