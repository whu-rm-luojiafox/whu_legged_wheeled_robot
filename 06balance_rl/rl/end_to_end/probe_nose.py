"""Replay the 17:47 blue roadway incident in native MuJoCo.

The ring log begins five ticks into W. Spawn and stance were inferred from
the *approach* only. Never write a simulated state during the replay.
Use --legacy for the archived controller + field, --old-controller for the
archived controller on the current geometry. Select versions in a fresh process.
"""
import argparse
import json
import math
from pathlib import Path
import sys
import types
from unittest.mock import patch

import mujoco as mj
import numpy as np

HERE = Path(__file__).resolve().parent
RESULTS = HERE.parents[1] / 'results'
ARCHIVE = RESULTS / 'pre_landing_backup'
TRACE = json.loads((RESULTS / 'jump_1747.json').read_text('utf-8'))
PRESS = next(i for i, row in enumerate(TRACE) if '+7' in row['keys'])


def select_archive(controller, geometry):
    """Only used from the CLI, in an isolated interpreter before loading Live."""
    import skills  # set up field import path
    import rmuc2027
    if geometry:
        mod = types.ModuleType('rmuc2027.field')
        mod.__file__ = str(ARCHIVE / 'field.py')
        exec(compile(Path(mod.__file__).read_text('utf-8'), mod.__file__, 'exec'), vars(mod))
        mod.HERE = RESULTS.parent / 'simulation' / 'rmuc2027'
        sys.modules[mod.__name__] = rmuc2027.field = mod
    if controller:
        sys.path.insert(0, str(ARCHIVE))


def apply(s, j, turn=True, reverse=True):
    for key in TRACE[j]['keys']:
        if j > PRESS and ((not turn and key[1:]=='A') or (not reverse and key[1:]=='S')):
            continue
        s.key(key[1:], key[0]=='+')


def fresh(x=-5.4364,y=-2.8095,yaw=-110.51,length=.2095,seed=31,wait=80,mu=1.,gas=100.):
    """New F scene, straightened by the recorded A/D inputs, just before +7.

    yaw is the initial heading in degrees. length is the initial driving target.
    """
    from live_control import Live, SPAWNS
    with patch.dict(SPAWNS, {'F':(x,y,math.radians(yaw))}):
        s=Live('F',seed=seed,friction=mu)
    p=s.p
    p.m.actuator_biasprm[6:8,0]=gas
    s.op.length=length
    for _ in range(wait):
        s.tick()
    s.key('W')
    for _ in range(4):
        s.tick()
    errors=[]
    for j in range(PRESS):
        apply(s,j)
        s.tick()
        errors.append(np.linalg.norm(p.d.qpos[:3]-TRACE[j]['xyz']))
    s.approach_max_mm=1000*max(errors)
    return s


def sample(s):
    p=s.p
    m=p.d.xmat[p.base]
    return dict(xyz=p.d.qpos[:3].round(5).tolist(),yaw=round(math.degrees(math.atan2(m[3],m[0])),3),
                vx=round(float(p.d.qvel[:2]@m[[0,3]]),5),tilt=round(p.tilt(),3),event=s.event,
                wheel_z=round(s.wheel_bottom,4),gap=round(s.gap,4) if s.ledge is not None else None)


def rollout(s=None,turn=True,hook=None,*,reverse=True,detail=False):
    """Replay key edges. hook(s, i) runs after inputs, before tick. i=0 is +7."""
    if s is None:
        s=fresh()
    p=s.p
    result=dict(start=sample(s),approach_max_mm=round(float(s.approach_max_mm),3))
    history=[]
    hits={}
    t0=p.d.time
    force=np.zeros(6)
    advance=p.substep
    def observed():
        advance()
        for j,c in enumerate(p.d.contact):
            a,b=map(int,c.geom)
            if b in p.surfaces:a,b=b,a
            if a not in p.surfaces or c.dist>0:continue
            mj.mj_contactForce(p.m,p.d,j,force)
            if force[0]<1.:continue
            if b in p.wheel_geoms:
                if c.pos[1]>-5.34:continue
                part=p.m.body(p.m.geom_bodyid[b]).name
            else:part='body'
            name=part+('_side' if abs(c.frame[2])<=.8 else '')
            if name not in hits or force[0]>hits[name]['peak_n']:
                hits[name]=dict(first_ms=hits.get(name,{}).get('first_ms',round(1000*(p.d.time-t0),2)),
                                peak_ms=round(1000*(p.d.time-t0),2),surface=p.m.geom(a).name,
                                peak_n=round(float(force[0]),2),peak_xyz=c.pos.round(5).tolist(),
                                peak_normal=c.frame[:3].round(5).tolist())
    with patch.object(p,'substep',observed):
        for j in range(PRESS,len(TRACE)):
            i=j-PRESS
            apply(s,j,turn,reverse)
            if hook:hook(s,i)
            s.tick()
            row=sample(s)
            history.append(row)
            if s.phase=='JUMP' and 'jump' not in result:result.update(jump=row,jump_i=i)
            if i==0:result['key']=row
            if i==42:result['before_turn']=row
    a=p.monitor
    result.update(end=history[-1],peak_tilt=max(row['tilt'] for row in history),
                  face=bool(a and a.face),body=bool(s.footing.impact or (a and a.body) or
                                                  any(n.startswith('body') for n in hits)),
                  part=s.footing.name,guard=bool(s.guard),contacts=hits)
    result['ok']=bool(a and a.ok and not result['face'] and not result['body'] and s.event=='TOP'
                      and p.tilt()<6. and -7.49<p.d.qpos[1]<-5.41)
    if detail:result['history']=history
    return result


def matrix(yaw):
    """Same input log, independent small perturbations around the estimated approach."""
    rows=[]
    rng=np.random.default_rng(1747)
    for i in range(16):
        kwargs=dict(yaw=yaw)
        if i>=4:
            kwargs.update(x=-5.4364+float(rng.uniform(-.012,.012)),
                          y=-2.8095+float(rng.uniform(-.009,.009)),
                          yaw=yaw+float(rng.uniform(-.7,.7)),seed=730+i,
                          mu=float(rng.uniform(.92,1.08)),gas=float(rng.uniform(98.,102.)))
        rows.append(dict(state=kwargs,turn=i not in [1,3],reverse=i not in [2,3]))
    return rows


def replay(case):
    return dict(case=case,**rollout(fresh(**case['state']),turn=case['turn'],reverse=case['reverse']))


if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--legacy',action='store_true')
    cli.add_argument('--old-controller',action='store_true')
    cli.add_argument('--old-geometry',action='store_true')
    cli.add_argument('--yaw',type=float,default=-110.51)
    cli.add_argument('--no-turn',action='store_true')
    cli.add_argument('--no-reverse',action='store_true')
    cli.add_argument('--detail',action='store_true')
    cli.add_argument('--matrix',action='store_true')
    cli.add_argument('--workers',type=int,default=3)
    cli.add_argument('--tag')
    args=cli.parse_args()
    versions=args.legacy or args.old_controller,args.legacy or args.old_geometry
    if args.matrix:
        from concurrent.futures import ProcessPoolExecutor
        with ProcessPoolExecutor(max_workers=args.workers,initializer=select_archive,initargs=versions) as pool:
            out=dict(rows=list(pool.map(replay,matrix(args.yaw))))
    else:
        select_archive(*versions)
        out=rollout(fresh(yaw=args.yaw),turn=not args.no_turn,reverse=not args.no_reverse,detail=args.detail)
    if args.tag and args.tag.isidentifier():
        (RESULTS/f'probe_nose_{args.tag}.json').write_text(json.dumps(dict(options=vars(args),**out),indent=2))
    out.pop('history',None)
    if args.matrix:
        for i,r in enumerate(out['rows']):
            print(i,r['end']['event'],r['part'],r['peak_tilt'],r['end']['tilt'],r['ok'])
    else:print(json.dumps(out,indent=2))
