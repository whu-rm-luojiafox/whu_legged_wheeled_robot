"""Repeat frozen V9 tests with contact timing. Diagnostics never modify actions."""
import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from unittest.mock import patch
import audit_skills9 as skills
import audit_drive9 as driving
import audit_recover9 as ar
import recover9
from runtime9 import ROOT,CONFIG,install
import numpy as np
from check_body_geometry import visual_model,visual_id,verts,triangles,clipped_bounds

@lru_cache(None)
def base_mesh():
    m=visual_model(skills.view().controller('1',31).p)
    j=visual_id(m,'base_link')
    return triangles(m,j,verts(m,j))

def body_gap(p):
    """Exact minimum base mesh Z above the test step, clipped at its front edge."""
    tri=base_mesh()@p.d.xmat[p.base].reshape(3,3).T+p.d.xpos[p.base]
    centre=p.d.geom_xpos[p.step_id]
    size=p.m.geom_size[p.step_id]
    assert np.max(np.abs(tri[:,:,1]-centre[1]))<size[1]
    box=clipped_bounds(tri,0,centre[0]-size[0],centre[0]+size[0])
    return round(1e3*(box[0,2]-centre[2]-size[2]),3)

def ablate(case):
    with patch.object(recover9,'attach',lambda s:s):
        return ar.test(skills.view(),case,False)

def observe(job):
    kind,case=job
    obs=dict(wheel_face=None,first_action=None,first_hit=None)
    def instrument(s,model,diagnose=False):
        install(s,model,True)
        sample=s.footing.observe
        def measure(p):
            sample(p)
            d=s.trace9
            if obs['first_hit'] is None and d.pairs:
                a=min(d.pairs.values(),key=lambda a:a['first_s'])
                link=s.p.base
                rel=(np.array(a['xyz'])-s.p.d.xpos[link])@s.p.d.xmat[link].reshape(3,3)
                obs['first_hit']=round(a['first_s'],6)
                obs['part']=d.alias.get(a['geom'],a['geom'])
                obs['surface']=a['surface']
                obs['impact_local_m']=rel.round(4).tolist()
                obs['visual_base_gap_mm']=body_gap(p)
            if d.wheel_faces and obs['wheel_face'] is None:obs['wheel_face']=round(p.d.time,6)
        s.footing.observe=measure
        original=s.tick
        def tick():
            t=s.p.d.time
            result=original()
            if obs['first_action'] is None and (s.curb9.active if kind=='W' else s.perch.k>0):
                obs['first_action']=round(t,6)
            return result
        s.tick=tick
        return s
    if kind=='W':
        with patch.object(driving,'install',instrument):
            row=driving.run((case,'V9'))
    else:
        with patch.object(skills,'install',instrument):
            row=skills.climb(case)
    if obs['first_hit'] is not None and obs['first_action'] is not None:
        obs['lead_ms']=round(1000*(obs['first_hit']-obs['first_action']),3)
    return dict(case=case,signals=obs,result=row)

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--tag',required=True)
    args=p.parse_args()
    if not args.tag.isalnum():raise ValueError('Use an alphanumeric tag')
    path=ROOT/f'results/contact9_{args.tag}.json'
    if path.exists():raise FileExistsError(path)
    dr=json.loads((ROOT/'results/drive9_heldout1.json').read_bytes())
    sk=json.loads((ROOT/'results/skills9_integrated1.json').read_bytes())
    assert sk['config']==dr['config']==json.loads(CONFIG.read_bytes())
    cases=[c for c in driving.scenarios(dr['seed']) if c['name']=='up05']
    fcases=[r['case'] for r in sk['climb32']]
    with ProcessPoolExecutor(3) as pool:
        f=list(pool.map(observe,[('F',c) for c in fcases]))
        w=list(pool.map(observe,[('W',c) for c in cases]))
        off=list(pool.map(ablate,ar.CASES))
    assert [x['result'] for x in f]==sk['climb32']
    assert [x['result'] for x in w]==[r for r in dr['groups']['V9'] if r['name']=='up05']
    for key,rows in [('W',w),('F',f)]:
        lead=[r['signals']['lead_ms'] for r in rows if 'lead_ms' in r['signals']]
        print(key,len(lead),np.percentile(lead,[0,50,100]) if lead else None)
    print('no recovery overlay',sum(r['controllable'] for r in off))
    with path.open('x') as out:
        json.dump(dict(config=sk['config'],W=w,F=f,without=off),out,indent=2,allow_nan=False,default=float)
