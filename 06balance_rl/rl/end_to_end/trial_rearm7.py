"""Offline comparison for additional left, inverted, and off-axis rear falls."""
from concurrent.futures import ProcessPoolExecutor
from unittest.mock import patch
import json
import numpy as np

from drive import ROOT
import check_rearm7 as check
from rearm7 import rearm as previous, HIPS, roll


def candidate(s):
    if previous(s):
        return True
    if (s.phase!='RIGHTING' or s.recheck is None or s.kind not in ('left','rear','inverted','front')
            or s.index or s.guard or not s.op.enabled or s.reorient):
        return False
    p = s.p
    q = p.d.qpos[p.qp[HIPS]].reshape(2,2)
    z = p.d.xmat[p.base,8]
    gyro = np.linalg.norm(p.d.sensor('chassis_gyro').data)
    wheels = p.d.qvel[p.qv[1::3]]
    if not (z<-.23 and q.min()>-7. and q.max()<2.5 and q.min()<-1.5
            and np.all(abs(q[:,0]-q[:,1]-.48)<.1) and max(abs(wheels))<42. and gyro<3.):
        return False
    path = roll(p, .10)
    if len(path)>220:
        return False
    s.path = path
    s.recheck = len(path)+64
    s.rearm7_tag = 'overcentre_' + s.kind
    if s.kind=='inverted':
        s.kind='tipped'
    s.message('V7   |   simulated rollover, front support')
    return True


def evaluate(j):
    with patch.object(check,'old',previous),patch.object(check,'new',candidate):
        return check.pair(j)


if __name__=='__main__':
    named=[]
    for group in ('newtimes','extra'):
        p=ROOT/'results'/f'rearm7_{group}_a.json'
        named.extend((r['case'],r['shift'],r['off']) for r in json.loads(p.read_bytes())['rows']
                     if r['v7']['paths'][0]['pre']['tilt']>90)
    separate=[(10,dt,wait) for dt in (-9,-5,-1,3,7,9) for wait in (66,115)]
    jobs=named+separate
    with ProcessPoolExecutor(3) as pool:
        rows=list(pool.map(evaluate,jobs))
    changed=[r for r in rows if any('overcentre' in p['tag'] for p in r['v7']['paths'])]
    for r in changed:
        print(r['case'],r['shift'],r['off'],[(r[k]['ok'],round(r[k]['load']['peak_n']),round(r[k]['load']['impulse_10ms_ns'],2)) for k in ('v62','v7')])
    out=ROOT/'results/rearm7_extra_candidate.json'
    with out.open('x') as f:
        json.dump(dict(baseline='A',candidate='B',extra=separate,rows=rows),f,indent=2,allow_nan=False)
