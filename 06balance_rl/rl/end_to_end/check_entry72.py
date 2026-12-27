"""Offline geometry only. Measure transport of the main body before the first 20 cm hit."""
from itertools import product
import argparse
import json
import numpy as np
from wall71 import FirstContact, ROOT
from explore71 import Preview71


class Entry(FirstContact):
    def observe(self,p):
        if self.hits:return
        super().observe(p)
        if not self.hits:return
        box=p.m.geom('stackforce_a954aeb8_4f19_47fd_b0ae_d17b3ab36e1a').id
        points=(np.array(list(product((-1.,1.),repeat=3)))*p.m.geom_size[box])@p.d.geom_xmat[box].reshape(3,3).T
        points+=p.d.geom_xpos[box]
        lowest_front=points[points[:,0].argsort()[-4:],2].min()
        self.hits[0].update(overhang_cm=float(100*(points[:,0].max()-self.edge)),
                             front_height_cm=float(100*lowest_front),
                             base_x_cm=float(100*(p.d.xpos[p.base,0]-self.edge)),
                             wheel_gap_cm=float(100*min(self.hits[0]['wheel_gap_m'])))


def measure():
    for version in ('v7','v71'):
        preview=Preview71(reference=version=='v7')
        for h,seed in product((22,26,28,30,32,34),(31,32,33)):
            s=preview.controller('9',seed)
            s.op.length=h/100
            for _ in range(180):s.tick()
            assert s.phase=='DRIVE' and not s.guard
            monitor=s.p.monitor=Entry(s)
            s.key('W')
            for _ in range(250):
                s.tick()
                if monitor.hits:break
            assert monitor.hits
            first=monitor.hits[0]
            s.p.monitor=None
            for _ in range(60):s.tick()
            yield dict(version=version,seed=seed,cm=h,**first,
                       guard_after=s.guard,tilt_after=float(s.p.tilt()),
                       trailing_axle_after_cm=float(100*(s.p.d.xpos[s.p.wheels,0].min()-monitor.edge)))


if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--tag',required=True)
    args=cli.parse_args()
    out=ROOT/f'results/entry72_{args.tag}.json'
    if out.exists():raise FileExistsError(out)
    rows=list(measure())
    with out.open('x') as f:json.dump(rows,f,indent=2,allow_nan=False)
    for k in range(0,len(rows),3):
        g=rows[k:k+3]
        print(g[0]['version'],g[0]['cm'],set(r['part'] for r in g),
              [round(r['overhang_cm'],2) for r in g], [round(r['trailing_axle_after_cm']) for r in g])
