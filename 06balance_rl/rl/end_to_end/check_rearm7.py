"""Manual R-off/R-on paired V6.2 vs V7. Control-independent scoring."""
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
import argparse
from unittest.mock import patch
import json
import numpy as np
import mujoco as mj

from drive import ROOT
from explore62 import Preview62
from check_rearm62 import state, base
from rearm62 import rearm as old
from rearm7 import rearm as new
from train_rearm7 import TIMING


class Audit:
    def __init__(self, p):
        self.p = p
        self.peak = self.rate = self.contact = self.travel = 0.
        self.f = np.zeros(6)
        self.loads = []
        self.hips = p.qv[[0,2,3,5]]
        self.site = ''

    def observe(self):
        p = self.p
        dt = p.m.opt.timestep
        self.rate = max(self.rate, float(np.linalg.norm(p.d.sensor('chassis_gyro').data)))
        self.travel += float(np.abs(p.d.qvel[self.hips]).mean()) * dt
        total = 0.
        for i,c in enumerate(p.d.contact):
            a,b = map(int,c.geom)
            if b in p.footing.surfaces:
                a,b = b,a
            if a not in p.footing.surfaces or b in p.footing.wheels or c.dist > 0:
                continue
            mj.mj_contactForce(p.m,p.d,i,self.f)
            total += float(self.f[0])
            if self.f[0] > self.peak:
                self.peak = float(self.f[0])
                self.site = p.m.body(p.m.geom_bodyid[b]).name
        self.contact += dt * (total > 1)
        self.loads.append(total)

    def report(self):
        dt = self.p.m.opt.timestep
        impulse = np.convolve(self.loads, np.ones(round(.010/dt)), mode='valid')
        return dict(peak_n=self.peak, site=self.site, body_s=self.contact,
                    impulse_10ms_ns=float(impulse.max())*dt, travel_rad=self.travel,
                    gyro_peak_rad_s=self.rate, samples=len(self.loads))


def run(job, candidate):
    c,shift,delay = job
    s = Preview62().controller(*base.CASES[c][:2])
    p = s.p
    paths = []
    audit = Audit(p)
    original = p.substep

    def observe():
        original()
        if paths:
            audit.observe()

    def activate(ctrl):
        initial=state(ctrl)
        initial.pop('mjSTATE_INTEGRATION')
        applied = candidate(ctrl)
        paths.append(dict(pre=initial, changed=bool(applied),
                          tag=getattr(ctrl,'rearm7_tag','base'),
                          ticks=0 if ctrl.path is None else len(ctrl.path)))

    class Cached:
        @staticmethod
        def controller(course, seed):
            return s

    p.substep=observe
    s.driver.rearm=activate
    with patch.object(base,'DRIVE',base.DRIVE+shift), patch.object(base,'OFF',delay):
        result = base.run(Cached(), *base.CASES[c])
    assert paths
    result.update(paths=paths, load=audit.report())
    return result


def pair(j):
    a,b = run(j,old),run(j,new)
    assert a['before']==b['before'] and a['paths'][0]['pre']==b['paths'][0]['pre']
    return dict(case=j[0], shift=j[1], off=j[2], v62=a, v7=b)


def summary(rows):
    changed = [r for r in rows if any(x['tag']!='base' for x in r['v7']['paths'])]
    return dict(total=len(rows), old=sum(r['v62']['ok'] for r in rows), new=sum(r['v7']['ok'] for r in rows),
                lost=sum(r['v62']['ok'] and not r['v7']['ok'] for r in rows),
                changed=len(changed),
                load={k:{m:[round(fn([r[k]['load'][m] for r in changed]),3) for fn in (np.mean,max)]
                      for m in ('peak_n','impulse_10ms_ns','gyro_peak_rad_s','travel_rad','body_s')}
                      for k in ['v62','v7']} if changed else {})


def main():
    args=argparse.ArgumentParser()
    args.add_argument('--tag',required=True)
    args.add_argument('--group',choices=('nominal','stress','newtimes','extra'),required=True)
    options=args.parse_args()
    if not options.tag.isalnum():
        args.error('alphanumeric tag required')
    out=ROOT/'results'/f'rearm7_{options.group}_{options.tag}.json'
    if out.exists():raise FileExistsError(out)
    jobs = {'nominal':[(c,0,28) for c in range(len(base.CASES))],
            'stress':TIMING,
            'newtimes':[(c,dt,off) for c in (10,13,17) for dt in (-6,-2,2,6) for off in (53,76,110)],
            'extra':[(c,dt,off) for c in (5,8,9,11,12,14,15,16) for dt in (-6,6) for off in (57,103)]}[options.group]
    with ProcessPoolExecutor(3) as pool:
        rows=list(pool.map(pair,jobs))
    deep=[r for r in rows if r['v62']['paths'][0]['pre']['tilt']>=90]
    report = dict(sha256=sha256(Preview62().model.read_bytes()).hexdigest(),
                  rearm7_sha=sha256((ROOT/'rl/end_to_end/rearm7.py').read_bytes()).hexdigest(),
                  group=options.group, mujoco=mj.__version__,summary=summary(rows), deep=summary(deep),rows=rows)
    with out.open('x') as f:
        json.dump(report, f, indent=2, allow_nan=False)
    print(report['group'],report['summary'],report['deep'],flush=True)
    print('Losses',[(i,r['case'],r['shift'],r['off']) for i,r in enumerate(rows) if r['v62']['ok'] and not r['v7']['ok']],flush=True)


if __name__=='__main__':
    main()