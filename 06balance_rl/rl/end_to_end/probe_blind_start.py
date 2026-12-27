"""Sim-only test of a propulsion correction using only IMU and wheel/hip encoders."""
import argparse,json
from concurrent.futures import ProcessPoolExecutor
from unittest.mock import patch
import numpy as np
from check_manual_routes import trial,Case
from manual_live import ManualLive,R,ROOT

def run(job):
    v,t,i,release,model,deck=job
    import check_manual_routes as routes
    from contextlib import nullcontext
    old=routes.spawn
    def spawn(*args):
        s,axis,edge=old(*args)
        # Set initial flat run-up distance from independent nominal trajectory,
        # before any movement. No scene changes after the simulation starts.
        s.p.d.qpos[0]+=edge-deck
        import mujoco
        mujoco.mj_forward(s.p.m,s.p.d)
        return s,axis,edge
    cue=patch.object(routes,'spawn',spawn) if deck else nullcontext()
    with cue:
        return trial((Case('edge' if deck else 'flat','9' if deck else '1',speed=v,drive_ticks=t,release_w=release),i,54912,model))
if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--n',type=int,default=1)
    p.add_argument('--stride',type=int,default=1)
    p.add_argument('--model')
    p.add_argument('--deck',action='store_true')
    p.add_argument('--release',type=int)
    p.add_argument('--tag',default='nominal')
    args=p.parse_args()
    expected={}
    if args.deck:
        for v in (2.,2.2):
            s=ManualLive()
            for _ in range(65):s.tick()
            s.key('W')
            if v>2:s.key('SHIFT')
            for t in range(1,150):
                s.tick()
                expected[v,t]=max(s.p.d.xpos[s.p.wheels,0])+R+.34*v
    jobs=[(v,t,i,args.release,None if not args.model else ROOT/args.model,expected.get((v,t)))
          for v,k in [(2.,67),(2.2,74)] for t in range(k,k+56,args.stride) for i in range(args.n)]
    with ProcessPoolExecutor(max_workers=3) as pool:rows=list(pool.map(run,jobs))
    passed=sum(r['ok'] for r in rows)
    print('Passed',passed,len(rows),'peak',max(r['peak_tilt'] for r in rows),'max delay',max(r['arcs'][0]['lift_s'] for r in rows if r['arcs']))
    for r in rows:
        if not r['ok'] or r['first_phase']!='JUMP':print(r['speed'],r['drive_ticks'],r['seed'],r['fail'],r['peak_tilt'],r['starts_s'])
    (ROOT/f'results/blind_start_{args.tag}.json').write_text(json.dumps(dict(options=vars(args),passed=passed,rows=rows),indent=2))
