"""CPU-only CEM fit of dynamic transition into the frozen second-hop policy."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import numpy as np
from chain5 import Rebound, rebound_command
from check_manual_routes import Case, spawn
from double_feedback import load
from drive import ROOT, R


def capture(gap,seed=31,mu=1.,gas=100.,wait=65):
    case=Case('chain','T',2.,gap=gap,hops=2)
    s,axis,edge=spawn(case,seed,mu,0.)
    p=s.p
    p.m.actuator_biasprm[6:8,0]=gas
    for _ in range(wait):s.tick()
    s.key('W')
    for _ in range(240):
        if edge-max(p.d.xpos[p.wheels,axis])-R<=gap:break
        s.tick()
    s.key('7')
    for _ in range(20):s.tick()
    d=p.d
    return (d.qpos.copy(),d.qvel.copy(),d.qacc_warmstart.copy(),mu,d.ctrl[:6].copy(),gas),s.jump_speed


def init(data):
    from manual_live import ManualLive
    global bank,plant
    bank=[(snap,Rebound(speed)) for snap,speed in data]
    plant=ManualLive('T').p
    plant.footing=None
    plant.monitor=None


def trial(x,i,debug=False):
    p=plant
    snap,skill=bank[i]
    load(p,snap,0.)
    d=p.d
    cost=0.
    for k in range(20,34):
        u=rebound_command(p,k,skill,x)
        p.advance(u)
        pitch=-d.xmat[p.base,6]
        gyro=d.qvel[4]
        vx,vz=d.qvel[0],d.qvel[2]
        if debug:print(k+1,*np.round([pitch,gyro,vx,vz,d.ten_length[0],d.xpos[p.wheels[0],2]-.068,max(d.xpos[p.wheels,0])+4.82+.068],3))
        cost+=.4*abs(gyro)+4*abs(vx-1.79)+48*max(0.,abs(pitch)-.095)
        if k in (25,27,29,31,33):
            # Nominal posture and velocity anchors from the archived paired
            # trajectory. No position or contact targets in online inference.
            target=np.array([
                (.025,-1.62,1.93,1.35,.238),
                (-.031,.523,1.715,1.58,.305),
                (-.016,1.10,1.70,1.87,.375),
                (.04,1.56,1.64,1.03,.364),
                (.061,-.68,1.91,.51,.248),
            ][(k-25)//2])
            v=np.array([pitch,gyro,vx,vz,d.ten_length[0]])
            cost+=np.linalg.norm((v-target)*[65,2.,5,6,42])*(1 if k<29 else 2.5)
        if abs(pitch)>.28 or p.other_contact():return 150+8*(34-k)+cost
    return cost


def score(task):
    x,ids=task
    v=[trial(x,j) for j in ids]
    return float(np.mean(v)+.25*max(v))


def main():
    cli=argparse.ArgumentParser()
    cli.add_argument('--epochs',type=int,default=19)
    cli.add_argument('--tag',default='chain5_fit')
    cli.add_argument('--from-tag')
    args=cli.parse_args()
    data=[capture(g) for g in (.56,.62,.68)]
    center=np.zeros((5,3))
    center[0]=[-.30,-.10,7.0]
    sd=np.tile([.11,.09,4.],(5,1))
    sd[0]=[.15,.15,5.]
    if args.from_tag:
        center=np.asarray(json.loads((ROOT/f'results/{args.from_tag}.json').read_text())['offsets'])
        sd*=.35
    floor=.08*sd
    rng=np.random.default_rng(1260)
    best=center[None]
    with ProcessPoolExecutor(max_workers=3,initializer=init,initargs=(data,)) as pool:
        for i in range(args.epochs):
            points=np.clip(center+rng.normal(size=(24,5,3))*sd,[-.6,-.4,-14],[.42,.4,14])
            points[:len(best[:4])]=best[:4]
            points[4]=center
            ids=[0,1] if i<10 else [0,1,2]
            scores=np.array(list(pool.map(score,[(x,ids) for x in points])))
            best=points[scores.argsort()[:6]]
            sd=np.maximum(floor,.36*sd+.64*best.std(0))
            center=.12*center+.88*best.mean(0)
            print(i,round(scores.min(),3),round(np.median(scores),3),flush=True)
            log=dict(offsets=best[0].tolist(),score=scores.min(),epoch=i)
            (ROOT/f'results/{args.tag}.json').write_text(json.dumps(log,indent=2))


if __name__=='__main__':main()
