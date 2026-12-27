"""Native scene 9 and T. Approach from the existing start, no position edits."""
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from argparse import ArgumentParser
import json
import numpy as np
from explore11 import Preview11,ROOT,CONFIG

@lru_cache(None)
def view(version):return Preview11(reference=version=='v10',chain_test=version=='trial')

def rollout(case):
    reference,scene,delay=case
    s=view(reference).controller(scene,31)
    p=s.p
    for _ in range(85):s.tick()
    s.key('W')
    a=s.perch
    starts=[]
    speed=elapsed=None
    stops=[]
    was=a.state
    guard=False
    last=[]
    authorized=False
    for t in range(340):
        if t==delay:
            speed=float(p.d.qvel[0])
            s.key('F')
            authorized=bool(a.armed)
            s.key('F',False)
        if stops and t==stops[0]+6:s.key('W',False)
        s.tick()
        if was!=a.state:
            was=a.state
            if a.state=='active':starts.append(t)
            if a.state in ('handoff','aborted','cancelled'):stops.append(t)
        guard|=bool(s.guard)
        last.append((p.tilt(),s.trace9.both/16.,np.linalg.norm(p.d.qvel[:2]),
                     min(p.d.xpos[p.wheels,2])-.068,s.trace9.active))
        if guard or (stops and t>=stops[0]+145):break
    tail=np.asarray(last[-20:])
    control=bool(starts and stops and not guard and s.phase=='DRIVE'
        and tail[:,0].max()<6. and tail[:,1].mean()>.8 and tail[:,2].mean()<.25
        and tail[:,3].min()>(.175 if scene=='9' else .27) and not tail[:,4].any())
    return dict(version=reference,course=scene,press_s=.02*delay,
                speed_at_press=speed,authorized=authorized,action_after_s=.02*(starts[0]-delay) if starts else None,
                starts=starts,stops=stops,guard=guard,controlled=control,loads=s.load10,
                end_reference_cm=round(s.op.length*100,2),end_height_cm=round(s.op.height*100,2),
                end_wheel_z=float(tail[-1,3]),end_speed=float(tail[-1,2]),end_tilt=float(tail[-1,0]))
if __name__=='__main__':
    cli=ArgumentParser()
    cli.add_argument('--tag',required=True)
    a=cli.parse_args()
    dest=ROOT/f'results/nativeF11_{a.tag}.json'
    if dest.exists():raise FileExistsError(dest)
    cfg=CONFIG.read_bytes()
    jobs=[(v,c,t) for c,times in [('9',(0,45,85,105,120,130,140,150)),('T',(0,15,25,35,45,55))]
          for v in ('v10','v11','trial') for t in times]
    with ProcessPoolExecutor(3) as pool:
        rows=list(pool.map(rollout,jobs))
    assert CONFIG.read_bytes()==cfg
    for r in rows:print(r['course'],r['version'],r['press_s'],r['starts'],r['controlled'],r['end_reference_cm'])
    with dest.open('x') as f:json.dump(dict(config=json.loads(cfg),cases=rows),f,indent=2,allow_nan=False,default=float)
