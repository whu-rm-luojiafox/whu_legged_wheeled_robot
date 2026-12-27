"""Check triangle coverage in the compiled collision frame, plus pose support errors."""
import argparse
from itertools import product
from hashlib import sha256
import json
import numpy as np
import mujoco as mj
from geometry10 import geometry,CORE,ROOT
from check_body_geometry import verts,triangles,visual_id,visual_model,normal
from explore9 import Preview9

def clip(tri,axis,direction,level):
    """Keep points with signed plane distance <= 0. Split quads into two triangles."""
    d=(tri[:,:,axis]-level)*direction
    n=(d<=0).sum(1)
    arrays=[tri[n==3]]
    for size in (1,2):
        mask=n==size
        if not mask.any():continue
        p=tri[mask]
        inside=d[mask]<=0
        idx=np.argmax(inside if size==1 else ~inside,axis=1)
        a,b,c=p[np.arange(len(p))[:,None],(idx[:,None]+np.arange(3))%3].transpose(1,0,2)
        def cut(q):return a+(q-a)*((level-a[:,axis])/(q[:,axis]-a[:,axis]))[:,None]
        u,v=cut(b),cut(c)
        if size==1:arrays.append(np.stack((a,u,v),1))
        else:arrays.extend((np.stack((b,u,v),1),np.stack((b,c,v),1)))
    return np.concatenate(arrays)

def uncovered(tri,boxes):
    # Subtract the union, triangle by triangle. A test on vertices alone could
    # miss a long face spanning a gap between two sections.
    rest=tri
    for name,(lo,hi) in boxes.items():
        if not len(rest):break
        inside=((rest>=lo)&(rest<=hi)).all(2).all(1)
        rest=rest[~inside]
        candidate=((rest.min(1)<=hi)&(rest.max(1)>=lo)).all(1)
        outside=[rest[~candidate]]
        work=rest[candidate]
        for axis,d in product((2,0,1),(1,-1)):
            if not len(work):break
            # Small overlap resolves cuts lying exactly on the outer plane.
            level=(hi if d==1 else lo)[axis]
            crossing=((work[:,:,axis]-level)*d>0).any(1)
            outside.append(clip(work[crossing],axis,-d,level))
            work=clip(work,axis,d,level)
        rest=np.concatenate(outside)
    return rest

def sections(m):
    ids=[i for i in range(m.ngeom) if m.geom_bodyid[i]==m.body('base_link').id and
        m.geom_type[i]==mj.mjtGeom.mjGEOM_BOX and (m.geom_conaffinity[i] or m.geom_contype[i])]
    boxes={}
    for i in ids:
        assert np.allclose(m.geom_quat[i],[1,0,0,0])
        pts=verts(m,i)*1000
        boxes[m.geom(i).name]=(pts.min(0)-1.e-6,pts.max(0)+1.e-6)
    return boxes

def support(points,directions):
    return np.concatenate([(points@d.T).min(0) for d in np.array_split(directions,24)])

def main():
    cli=argparse.ArgumentParser()
    cli.add_argument('--tag',required=True)
    args=cli.parse_args()
    out=ROOT/f'results/geometry10_{args.tag}.json'
    if out.exists():raise FileExistsError(out)
    preview=Preview9()
    s=preview.controller('1',31)
    visual=visual_model(s.p)
    g=visual_id(visual,'base_link')
    mesh=verts(visual,g)*1000.
    tri=triangles(visual,g,mesh)
    poses=np.array(list(product(range(-45,46),range(-20,21,2))))
    directions=np.array([normal(*a) for a in poses])
    exact=support(mesh,directions)
    data=dict(triangles=len(tri),vertices=len(mesh),angles=len(poses),models={},
              source=sha256((ROOT/'simulation/light_visuals.zip').read_bytes()).hexdigest())
    for mode in ('v9','split'):
        with geometry(mode):p=preview.controller('1',31).p
        for attr in ('body_mass','body_inertia','body_pos','body_ipos','jnt_axis','dof_damping','actuator_forcerange','key_qpos'):
            assert np.array_equal(getattr(s.p.m,attr),getattr(p.m,attr)),attr
        boxes=sections(p.m)
        leftover=uncovered(tri,boxes)
        if len(leftover):
            print('uncovered',len(leftover),leftover.min((0,1)),leftover.max((0,1)),leftover[:2])
            raise ValueError('Chassis triangle lies outside envelope')
        a=np.concatenate([verts(p.m,p.m.geom(k).id)*1000 for k in boxes])
        diff=exact-support(a,directions)
        idx=diff.argmax()
        score=dict(boxes=len(boxes),uncovered=0,inertia_identical=True,
             abs_mean_mm=float(np.abs(diff).mean()),max_mm=float(diff[idx]),
             worst_angles_deg=poses[idx].tolist(),min_mm=float(diff.min()),
             p95_mm=float(np.percentile(diff,95)),above5mm=int((diff>5).sum()))
        assert score['min_mm']>-.001
        data['models'][mode]=score
        print(mode,score)
    with out.open('x') as f:json.dump(data,f,indent=2,allow_nan=False)
if __name__=='__main__':main()
