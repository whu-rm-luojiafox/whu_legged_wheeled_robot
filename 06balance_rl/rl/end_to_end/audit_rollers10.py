"""CAD clearance, passive rotation and approach sensitivity to unmeasured mounting details."""
import argparse,json
from concurrent.futures import ProcessPoolExecutor
from unittest.mock import patch
import numpy as np
import mujoco as mj
import audit_climb10 as tests
from drive import ROOT
from geometry10 import geometry
from rollers10 import centers,config
from audit_contact9 import base_mesh
from audit_geometry10 import clip
from explore9 import Preview9
from light_view import visual_model

def presets():
    for tag,dia,shift,lower in [('nominal',27,0,0),('small',25,-5,0),('large',29,5,3)]:
        c=config()
        c['diameter_mm']=dia
        c['corner']['front_x']+=shift
        c['corner']['rear_x']-=shift
        c['corner']['z']-=lower
        yield tag,c

def gap(c,tri):
    # Distance to a closed cylinder in xz after clipping each face to its y span.
    gaps={}
    for name,(x,y,z) in centers(c):
        half=c['width_mm']/2
        cut=clip(clip(tri,1,1,y+half),1,-1,y-half)
        p=cut[:,:,[0,2]]-[x,z]
        u=np.roll(p,-1,axis=1)-p
        f=(-np.sum(p*u,2)/np.maximum(np.sum(u*u,2),1e-20)).clip(0,1)
        cross=p[:,:,0]*u[:,:,1]-p[:,:,1]*u[:,:,0]
        inside=(cross.min(1)>0)|(cross.max(1)<0)
        md=0. if inside.any() else np.linalg.norm(p+f[:,:,None]*u,axis=2).min()
        gaps[name]=round(float(md-c['diameter_mm']/2),4)
    assert min(gaps.values())>0,gaps
    return gaps

def sanity():
    v=Preview9()
    with geometry('split'):old=v.controller('1',31).p
    with geometry('guides'):
        p=v.controller('1',31).p
        visual=visual_model(p)
        assert p.m.nq==visual.nq==29 and p.m.nv==28
        assert p.m.nu==old.m.nu==8 and np.array_equal(p.qv,old.qv)
        for attr in ['actuator_forcerange','actuator_gainprm','actuator_biasprm']:
            assert np.array_equal(getattr(p.m,attr),getattr(old.m,attr))
        mass=float(p.m.body_mass.sum()-old.m.body_mass.sum())
        assert abs(mass-.064)<1e-8
        # Isolate the bearings in free fall. Verify that each has its own angle.
        p.d.qpos[2]+=1.
        p.d.qvel[20:]=np.arange(8)*5.
        start=p.d.qpos[21:].copy()
        mj.mj_forward(p.m,p.d)
        for name,centre in centers(config()):
            j=p.m.joint(name+'_hinge')
            assert j.dofadr[0]>=20 and not j.limited[0]
            assert np.allclose(p.m.body(name).pos,np.array(centre)/1000.)
            assert np.allclose(j.axis,[0,1,0])
            assert np.allclose(p.m.geom(name).size[:2],[.0135,.0045])
            assert np.allclose(visual.body(name).pos,p.m.body(name).pos)
        p.advance(np.zeros(6),False)
        delta=p.d.qpos[21:]-start
        assert np.all(np.diff(delta)>0) and np.max(abs(p.d.actuator_force[:6]))==0.
        return dict(mass_added_kg=mass,dq_rad=delta.tolist(),actuated_shafts=6,gas=2,passive_rollers=8)

def run(job):
    case,profile,drive=job
    with patch.object(tests,'context',lambda _:geometry('guides',profile)):
        return tests.audit(case,None,'guides',drive)

if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--tag',required=True)
    cli.add_argument('--drive',default='runs/terrain10_g2/combo_20.onnx')
    cli.add_argument('--workers',type=int,default=3)
    args=cli.parse_args()
    path=ROOT/f'results/rollers10_{args.tag}.json'
    if path.exists():raise FileExistsError(path)
    tri=base_mesh()*1000.
    cases=list(tests.ac.fresh(12,10540003))
    data=dict(sanity=sanity(),drive=args.drive,sets={})
    with ProcessPoolExecutor(args.workers) as pool:
        for tag,prof in presets():
            gaps=gap(prof,tri)
            rows=list(pool.map(run,[(case,prof,args.drive) for case in cases]))
            stats=tests.summarize(rows)
            data['sets'][tag]=dict(profile=prof,radial_clearance_mm=gaps,summary=stats,rows=rows)
            print(tag,min(gaps.values()),[stats[k] for k in ('recovered','other_contact_episodes','roller_peak_N')],flush=True)
    with path.open('x') as f:json.dump(data,f,allow_nan=False,indent=2,default=float)
