"""Screen PPO checkpoints on native physics from independently generated approaches."""
import sys
from concurrent.futures import ProcessPoolExecutor
from double_skill import DoublePolicy
from fit_double import *
from double_feedback import load,features
from rmuc2027.field import SPAWNS

def bank(which):
    global p,s,base,states
    if which=='flat':
        p=plant()
        states=[(approach(i),.64,.03*i) for i in range(57,67)]
    else:
        s=Live('F');p=s.p
        states=[]
        for i in range(32):
            x=6.15 if i<16 else 6.11+.025*(i%4)
            seed=31 if i%4==0 else 411+i
            wait=[0,25,62,153][i//4%4]
            mu=[1.,1.,.94,1.06][i%4]
            gas=100 if i<8 else 100+(i%3-1)*2
            p.reset(seed=seed,spawn=(-x,0.,0.))
            p.m.geom_friction[:,0]=mu
            p.m.actuator_biasprm[6:8,0]=gas
            s.driver.clear()
            s.op.held.clear()
            s.op.length=.22
            for _ in range(wait):s.tick()
            s.key('W')
            for _ in range(70):
                if s.op.speed>1.82 and -4.82-max(p.d.xpos[p.wheels,0])-R<=.705:break
                s.tick()
            q=p.d.qpos.copy()
            states.append(((q,p.d.qvel.copy(),p.d.qacc_warmstart.copy(),mu,s.last_u,gas),0.,s.op.speed))
    base=np.load(ROOT/'runs/second04.npz')['path']

def test(path,verbose=False):
    row=[]
    for state,gap,v in states:
        load(p,state,gap)
        p.monitor=Check()
        policy=DoublePolicy(ROOT/f'runs/{path}.onnx',v,.22)
        peak=0
        one=two=False
        check=[]
        for j,b in enumerate(base):
            u=policy.command(p,j,b)
            p.advance(u)
            peak=max(peak,p.tilt())
            if j==21:one=not p.monitor.body and not p.monitor.face and peak<16 and p.d.xpos[p.wheels[0],2]>.25
            if j in (21,30,49):check.append(round(-float(p.d.xmat[p.base,6])*57))
            if peak>31:break
        two=one and peak<23 and not p.monitor.body and not p.monitor.face and p.d.xpos[p.wheels[0],2]>.35 and p.tilt()<12
        row.append([int(one),int(two),round(peak,1),p.monitor.body,p.monitor.face,check])
    if verbose:print(*row,sep='\n')
    return path,sum(r[0] for r in row),sum(r[1] for r in row),len(row)
if __name__=='__main__':
    what=sys.argv[1]
    paths=[str(f.relative_to(ROOT/'runs').with_suffix('')) for f in (ROOT/'runs'/sys.argv[2]).glob('step_*.onnx')]
    if len(sys.argv)>3:
        bank(what)
        print(test(sys.argv[2]+'/step_'+sys.argv[3],True))
    else:
        with ProcessPoolExecutor(max_workers=min(5,len(paths)),initializer=bank,initargs=(what,)) as pool:
            for x in pool.map(test,paths):print(x)
