"""Re-evaluate the exported PPO head on live jump observations."""
import numpy as np
import torch
from train_step import make_net
from live_control import Live
from step_skill import NIN,selected_step

def main():
    path=selected_step()
    net=make_net(NIN,3)
    net.load_state_dict(torch.load(path.with_suffix('.pt'),map_location='cpu',weights_only=True))
    samples=[]
    for k in ('9','8','0','J'):
        for v in (2.,2.2):
            s=Live(k)
            s.key('W')
            if v>2:s.key('SHIFT')
            for _ in range(220):
                if s.ready:break
                s.tick()
            s.key('7')
            s.key('7',False)
            for _ in range(130):
                s.tick()
                if s.phase=='JUMP' and s.index%2:
                    samples.append(s.skill.obs.copy())
                    if s.index==1:s.key('W',False)
    assert len(samples)==112
    y=np.stack([s.skill.net.run(None,{'proprio':x[None,:]})[0][0] for x in samples])
    ref=net(torch.tensor(np.stack(samples))).tanh().detach().numpy()
    err=np.abs(ref-y)
    print('ONNX vs PyTorch normalized correction, frames',len(samples),'maximum',err.max())
    assert err.max()<1e-5
if __name__=='__main__':main()
