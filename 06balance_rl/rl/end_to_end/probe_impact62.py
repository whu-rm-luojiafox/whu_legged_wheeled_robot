"""Offline, paired handoff probes on the captured F approach and its 14 offsets.

The v61 variant delegates to the original handoff of the selected model.
Use --tag NAME to keep each result under results/probe_impact62_NAME.json.
"""
import os
for name in ('OMP_NUM_THREADS', 'MKL_NUM_THREADS', 'OPENBLAS_NUM_THREADS'):
    os.environ[name] = '1'

import argparse
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
import json
from drive import ROOT, R
from explore6 import candidate
from incident61 import LOG, restore
from manual_prior import LAUNCH, RAMP

OFFSETS = [(x,y) for x in (0.,-.06,-.03,.03,.06) for y in (0.,-.05,.05)]
VARIANTS = ('v61','confirmed','impact','delayed','wheel','split','rolling','yaw','resync','rebound')


def probe(s, variant):
    """Only shorten the RAMP tail. Never set support flags or advance the physics."""
    original = s.driver.landing_handoff
    events = []
    first = None
    veto = False

    def handoff():
        nonlocal first, veto
        if (s.mode != RAMP or s.chain_active or s.jump_speed >= 1.70 or s.guard
                or not s.op.enabled or s.support.fault or not s.support.airborne
                or not 20 <= s.index < LAUNCH):
            return original()
        p = s.p
        _, pitch, yaw = p.d.sensor('chassis_gyro').data
        z = float(p.d.sensor('chassis_accel').data[2])
        left, right = R*p.d.qvel[p.qv[1::3]]
        snag = min(left,right) < 0. or abs(left-right) > .65 or abs(yaw) > 1.25
        impact = snag and z > 6.6
        if impact and first is None:
            first = s.index
        row = dict(index=s.index, pitch=round(float(pitch),3), yaw=round(float(yaw),3),
                   z=round(z,2), left=round(float(left),3), right=round(float(right),3),
                   landed=bool(s.support.landed), snag=bool(snag))
        events.append(row)
        if variant in ('resync','rebound'):
            # Wait out the yaw impulse. Require both wheels to roll forward again,
            # normal vertical acceleration and a reversal of the pitch rate.
            original()
            if (s.driver.twisted and s.support.landed and min(left,right)>0.
                    and 4.5<z<12. and pitch<0. and abs(yaw)>1.25):
                if (variant == 'resync' and abs(left-right)<.2) or (variant == 'rebound' and pitch < -2.):
                    s.index = LAUNCH
        elif variant in ('wheel','split','rolling','yaw'):
            if s.support.landed:
                veto |= bool(min(left,right) < 0. or abs(left-right) > .65)
                # In the rolling branch mild yaw requires corroborating wheel asymmetry.
                threshold = .45 if (variant == 'yaw' or variant == 'rolling' and abs(left-right)>.20) else .65
                if not veto and (abs(yaw) > threshold or pitch > 1.2):
                    s.index = LAUNCH
            elif variant == 'split':
                rates = p.d.qvel[p.qv].reshape(2,3)
                dq = rates[:,0]-rates[:,2]
                if min(dq)<-2. and max(dq)>3. and 4.5<z<11. and min(left,right)>0.:
                    s.index = LAUNCH
        elif variant == 'confirmed' and snag and s.support.landed:
            s.index = LAUNCH
        elif variant == 'impact' and impact:
            s.index = LAUNCH
        elif variant == 'delayed' and first is not None and s.index > first and snag:
            s.index = LAUNCH
        else:
            original()
        row['handoff'] = bool(s.index == LAUNCH)

    s.driver.landing_handoff = handoff
    return events


def run(job):
    path, variant, x, y = job
    s, todo = restore(path,x,y)
    events = probe(s, variant)
    hit = guard = touchdown = land = None
    peak = peak_tilt = 0.
    for j, r in enumerate(todo):
        if '+R' in r['keys']:
            break
        for key in r['keys']:
            s.key(key[1:],key[0]=='+')
        s.tick()
        # No scoring state is available to the handoff callback.
        if touchdown is None and s.support.landed: touchdown = j
        if land is None and s.phase == 'LAND': land = j
        if guard is None and s.guard: guard = j
        if hit is None and s.footing.worst: hit = j
        peak = max(peak, float(s.footing.worst))
        peak_tilt = max(peak_tilt, float(s.p.tilt()))
    tilt = round(float(s.p.tilt()),3)
    return dict(dx=x, dy=y, touchdown=touchdown, land=land, guard=guard, hit=hit,
                peak_n=round(peak,1), peak_tilt=round(peak_tilt,3), end_tilt=tilt,
                phase=s.phase, clean=bool(peak==0. and guard is None and s.phase=='DRIVE' and tilt<=6.),
                readings=events)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('variants',nargs='*',default=list(VARIANTS))
    parser.add_argument('--tag',default='timing')
    parser.add_argument('--model',help='Project-relative ONNX with a matching landing61 report')
    args = parser.parse_args()
    if not args.tag.isalnum() or any(name not in VARIANTS for name in args.variants):
        parser.error('Expected alphanumeric tag and variants from '+str(VARIANTS))
    dest = ROOT/f'results/probe_impact62_{args.tag}.json'
    if dest.exists(): raise FileExistsError(dest)
    path = ROOT/args.model if args.model else candidate(ROOT/'rl/drive61.json')
    digest = sha256(path.read_bytes()).hexdigest()
    baseline = json.loads((ROOT/f'results/landing61_{digest[:12]}.json').read_bytes())
    assert baseline['source_hash'] == sha256(LOG.read_bytes()).hexdigest()
    report = dict(model_sha256=digest, source_hash=baseline['source_hash'],
                  criteria=baseline['criteria'], variants={})
    # One parent plus one worker. Each process replays one world at a time.
    with ProcessPoolExecutor(1) as pool:
        for variant in args.variants:
            jobs = [(path,variant,x,y) for x,y in OFFSETS]
            futures = {i:pool.submit(run,job) for i,job in enumerate(jobs) if i%2}
            rows = [futures[i].result() if i%2 else run(job) for i,job in enumerate(jobs)]
            if variant == 'v61':
                for r,b in zip(rows,baseline['rows']):
                    assert all(r[k]==b[k] for k in ('dx','dy','peak_n','end_tilt','clean','phase')), (r,b)
            summary = dict(clean=sum(r['clean'] for r in rows),
                           body=sum(r['hit'] is not None for r in rows),
                           guards=sum(r['guard'] is not None for r in rows),
                           gained=[i for i,(r,b) in enumerate(zip(rows,baseline['rows'])) if r['clean'] and not b['clean']],
                           lost=[i for i,(r,b) in enumerate(zip(rows,baseline['rows'])) if not r['clean'] and b['clean']])
            print(variant,summary,[(r['land'],r['hit'],r['end_tilt']) for r in rows],flush=True)
            report['variants'][variant] = dict(summary,rows=rows)
    with dest.open('x') as f:
        json.dump(report,f,indent=2,allow_nan=False)


if __name__=='__main__':
    main()
