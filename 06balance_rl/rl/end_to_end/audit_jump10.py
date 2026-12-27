"""Paired manual-clock regressions. No controller uses the scoring geometry."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from hashlib import sha256
import json
from time import perf_counter
from unittest.mock import patch

import mujoco as mj
import numpy as np

import audit7
import check_handoff6 as h
from check_drive6 import Score
from drive import ROOT
from explore9 import Preview9
from geometry10 import geometry
from runtime9 import CONFIG
import jump10

KEYS = [('tap_still',0,1),('tap_accel',36,1),('tap_cruise',150,1),
        ('release_W',150,1,1,6),('release_air',61,15),('hold_still',0,130,3),
        ('hold_moving',150,130,3),('double',61,33,2,33,'T')]


@lru_cache(None)
def view():
    return Preview9()


def trial(job):
    case, policy, variant = job
    record = {}
    def scene(model,ticks,course='1'):
        with geometry(variant):
            s = view().controller(course,case.get('seed',31))
        if policy:
            jump10.attach(s,jump10.load(ROOT/policy))
        p = s.p
        assert p.m.geom('nose_plate').id > 0
        if variant=='guides':
            assert p.m.nq==29 and p.m.nv==28
        record['s'] = s
        if 'dx' in case:
            p.d.qpos[0] += case['dx']
            angle = .5*case['yaw']
            mj.mju_mulQuat(p.d.qpos[3:7], np.array([np.cos(angle),0.,0.,np.sin(angle)]),
                           p.d.qpos[3:7].copy())
            p.m.actuator_biasprm[6:8,0] = case['gas_N']
            p.m.geom_friction[p.wheel_geoms,0] *= case['mu_factor']
            mj.mj_forward(p.m,p.d)
        s.configure_drive()
        for _ in range(case.get('wait',65)):
            s.tick()
        if ticks:
            s.key('W')
        for _ in range(ticks):
            s.tick()
        record['approach'] = s.trace9.episode
        record['parts'] = {}
        tick0 = s.tick
        def measure():
            value = tick0()
            for pair in s.trace9.pairs.values():
                name = pair['geom']
                impulse = sum(pair['normal_n'])*s.trace9.dt
                record['parts'][name] = record['parts'].get(name,0.) + impulse
            return value
        s.tick = measure
        if course=='O':
            record['lower'] = p.monitor = Score(p,'down20')
        return s

    standard = h.ContactLog
    def logger(p,c,axis,edge):
        if c.course=='9':
            edge=float(p.m.geom_pos[p.step_id,0]-p.m.geom_size[p.step_id,0])
        return standard(p,c,axis,edge)

    with patch.object(h,'scene',scene),patch.object(h,'ContactLog',logger):
        row = h.jump(view().model,*case['input'])
    s = record['s']
    row.update(scenario=case,trim_ticks=s.jump10.count if policy else 0,
               total_body_episodes=s.trace9.episode,approach_body=record['approach'],
               by_part_Ns={name:round(v,4) for name,v in record['parts'].items()})
    if abs(sum(record['parts'].values())-row['body_ns']) > .001:
        raise AssertionError('Contact impulse differs from independent substep score')
    if row['total_body_episodes'] and not row['body']:
        row['fail'].append('approach_body' if record['approach'] else 'additional_body')
        row['body']=True
    if 'lower' in record:
        log=record['lower']
        row['lower_support']=sum(log.support)/log.support.maxlen
        if row['lower_support']<.80:
            row['fail'].append('wrong_surface')
    row['ok']=not row['fail']
    return row


def controls(policy,variant):
    rows=[]
    with geometry(variant):
        for t in (15,16,18,20,22,24):
            s = jump10.attach(view().controller('1',6203),jump10.load(ROOT/policy))
            row = audit7.test(s,.22,150,99,t)
            row['trim_ticks'] = s.jump10.count
            rows.append(row)
    assert any(row['trim_ticks'] for row in rows)
    return rows


def cases(args):
    yield 'manual20', [dict(input=['manual20',i,1,1,6,'9']) for i in range(149,169)]
    yield 'keys', [dict(input=x) for x in KEYS]
    yield 'double', [dict(input=['double',i,33,2,33,'T']) for i in range(55,68)]
    yield 'drop20', [dict(input=['drop20',i,2,1,20,'O'],wait=125)
                     for i in (69,70,72,74,76,78,80,82,84,86,88,90,92,94,96,98,100)]
    rng = np.random.default_rng(args.seed)
    yield 'fresh', [dict(input=['fresh',int(rng.integers(155,169)),1,1,
                                int(rng.integers(3,15)),'9'],
                         seed=args.seed+i,wait=int(rng.integers(58,92)),
                         dx=float(rng.uniform(-.034,.034)), yaw=float(rng.uniform(-.012,.012)),
                         gas_N=float(rng.uniform(98.,102.)),mu_factor=float(rng.uniform(.92,1.08)))
                    for i in range(args.n)]


def stats(rows):
    return dict(pass_count=sum(r['ok'] for r in rows),n=len(rows),
                body=sum(r['body'] for r in rows),face=sum(r['face'] for r in rows),
                roller_hits=sum(any(name.startswith('roller_') for name in r['by_part_Ns']) for r in rows),
                nonroller_hits=sum(any(not name.startswith('roller_') for name in r['by_part_Ns']) for r in rows),
                trim=sum(r['trim_ticks']>0 for r in rows),
                max_force=max(r['body_peak_n'] for r in rows),
                mean_impulse=round(float(np.mean([r['body_ns'] for r in rows])),3),
                passed_ticks=[r['w_ticks'] for r in rows if r['ok']])


def main(args):
    output = ROOT/'results'/('jump10_'+args.tag+'.json')
    if output.exists():
        raise FileExistsError(output)
    start = perf_counter()
    data = dict(geometry=args.geometry, config=json.loads(CONFIG.read_bytes()), seed=args.seed,
                policy=args.policy, policy_hash=sha256((ROOT/args.policy).read_bytes()).hexdigest(),
                stats={})
    if args.geometry=='guides':
        from rollers10 import config
        data['rollers']=config()
    control=None
    if args.paired:
        if not args.paired.isalnum():
            raise ValueError('Use the tag of a previous paired run')
        old=ROOT/'results'/('jump10_'+args.paired+'.json')
        control=json.loads(old.read_bytes())
        data['baseline_sha256']=sha256(old.read_bytes()).hexdigest()
        data['baseline_source']=str(old.relative_to(ROOT))
        for key in ('rollers','config','geometry'):
            if data.get(key)!=control.get(key):
                raise ValueError('Previous run differs in '+key)
    with ProcessPoolExecutor(args.workers) as pool:
        for name,items in cases(args):
            if name not in args.sections:
                continue
            if control and name!='fresh' and name in control:
                baseline=control[name]['base']
                if [r['scenario'] for r in baseline]!=json.loads(json.dumps(items)):
                    raise ValueError('Previous run differs in '+name)
                results=list(pool.map(trial,[(c,args.policy,args.geometry) for c in items]))
                data[name]=dict(base=baseline,candidate=results)
            else:
                results = list(pool.map(trial,[(c,p,args.geometry) for c in items for p in (None,args.policy)]))
                data[name] = dict(base=results[::2],candidate=results[1::2])
            data['stats'][name] = {k:stats(v) for k,v in data[name].items()}
            print(name,round(perf_counter()-start,1),data['stats'][name],flush=True)
    data['off'] = controls(args.policy,args.geometry)
    data['seconds'] = round(perf_counter()-start,2)
    with output.open('x') as f:
        json.dump(data,f,indent=2,allow_nan=False,default=float)


if __name__=='__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--tag',required=True)
    parser.add_argument('--paired')
    parser.add_argument('--policy',default='runs/jump10_b/policy.json')
    parser.add_argument('--geometry',choices=('split','guides'),default='guides')
    parser.add_argument('--workers',type=int,choices=(1,2),default=2)
    parser.add_argument('--seed',type=int,default=7923158)
    parser.add_argument('--n',type=int,default=32)
    parser.add_argument('--sections',nargs='+',default=['manual20','keys','double','drop20','fresh'])
    args = parser.parse_args()
    if not args.tag.isalnum() or args.n<1:
        parser.error('Use an alphanumeric tag and at least one trial')
    main(args)
