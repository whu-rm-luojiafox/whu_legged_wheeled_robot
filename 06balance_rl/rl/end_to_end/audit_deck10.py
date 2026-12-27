"""Ray check every compiled V10 centre ramp against the local RMUC profile."""
import argparse,json,math
import numpy as np
import mujoco as mj
from explore10 import Preview10,ROOT
from rmuc2027 import field


def validate(course):
    s=Preview10().controller(course,31)
    p=s.p
    assert p.m.opt.ccd_iterations==100 and abs(p.m.opt.ccd_tolerance-1.e-8)<1e-15
    assert not (p.m.opt.disableflags & int(mj.mjtDisableBit.mjDSBL_MULTICCD))
    out={}
    for end,sx in [('west',-1),('east',1)]:
        for part,inner,outer,z in field.CENTRE_RUNS:
            name=f'uc_{end}_{part}_crown'
            g=p.m.geom(name)
            assert g.id in p.surfaces and g.id in s.footing.surfaces
            assert mj.mj_name2id(p.m,mj.mjtObj.mjOBJ_GEOM,name[:-5]+'south')<0
            errors=[]
            # Ray/triangle tests can miss a shared edge at exactly y=0.
            # Verify both compiled ridge endpoints, then raycast both facets
            # down to one micrometre from the common line.
            mid=p.m.geom_dataid[g.id]
            start=p.m.mesh_vertadr[mid]
            verts=p.m.mesh_vert[start:start+p.m.mesh_vertnum[mid]] @ p.d.geom_xmat[g.id].reshape(3,3).T+p.d.geom_xpos[g.id]
            ridge=max(np.linalg.norm(verts-[sx*x,0.,z],axis=1).min()*1000 for x in (inner,outer))
            assert ridge<.002,(name,ridge)
            for y in np.r_[np.linspace(-.5399,-1.e-6,55),np.linspace(1.e-6,.5399,55)]:
                h=z-abs(y)*math.tan(field.CENTRE_ANGLE)
                for x in (inner+.0001,(outer+inner)/2,outer-.0001):
                    dist=mj.mj_rayMesh(p.m,p.d,g.id,np.array([x*sx,y,1.]),np.array([0.,0.,-1.]))
                    assert dist>0.,(name,x,y)
                    errors.append(abs(1.-dist-h)*1000)
            assert max(errors)<.002,(name,max(errors))
            out[name]=dict(rays=len(errors),max_height_error_mm=max(errors),ridge_endpoint_error_mm=ridge)
    return out

if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--tag',required=True)
    dest=ROOT/f'results/deck10_{cli.parse_args().tag}.json'
    result={c:validate(c) for c in ('F','T')}
    print(sum(i['rays'] for r in result.values() for i in r.values()),
          max(i['max_height_error_mm'] for r in result.values() for i in r.values()))
    with dest.open('x') as f:json.dump(result,f,indent=2,allow_nan=False)
