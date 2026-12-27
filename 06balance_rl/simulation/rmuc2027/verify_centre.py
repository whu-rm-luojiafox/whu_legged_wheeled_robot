"""Check live collision faces against the local RMUC 2027 CAD, including seams.

Run with the map build dependencies used by verify_geometry.py. No asset writes.
"""
from pathlib import Path
from types import SimpleNamespace
import xml.etree.ElementTree as ET
import zipfile

import mujoco as mj
import numpy as np

import build_field as build
import field
from embreex.rtcore_scene import EmbreeScene
from embreex.mesh_construction import TriangleMesh


def collision(detailed):
    xml=ET.fromstring('<mujoco><worldbody><geom name="floor" size="1"/>'
                      '<geom name="step" size="1"/></worldbody></mujoco>')
    field.configure(xml,detailed,lanes=True)
    m=mj.MjModel.from_xml_string(ET.tostring(xml,encoding='unicode'))
    plant=SimpleNamespace(m=m,motors=object() if detailed else None)
    field.install(plant,lanes=True)
    d=mj.MjData(m)
    mj.mj_forward(m,d)
    # Isolate actual contact surfaces, excluding the original disabled floor.
    m.geom_group[list(plant.surfaces)]=1
    return plant,d


def samples():
    # Grid cell centres, plus probes either side of vertical faces and seams.
    xs=np.arange(204,628)*.01+.005
    xs=np.r_[xs,[x+e for x in (2.04,3.87,4.02,4.82,6.28) for e in (-.0005,.0005)]]
    ys=np.r_[np.arange(-53,54)*.01,[-.5395,-.0005,.0005,.5395]]
    x,y=np.meshgrid(np.r_[xs,-xs],ys)
    # The grid beyond the patch still interpolates vertical steps over one
    # cell. Check the lateral seam away from these original 1 cm transitions.
    rim=xs[np.min(abs(xs[:,None]-np.array([3.87,4.02,4.82])),axis=1)>.015]
    xx,yy=np.meshgrid(np.r_[rim,-rim],[-.541,-.54,.54,.541])
    return np.c_[np.r_[x.ravel(),xx.ravel()],np.r_[y.ravel(),yy.ravel()]]


def cad(points):
    scene=EmbreeScene()
    path=Path(__file__).parent/build.SOURCE.rsplit('/',1)[1]
    with zipfile.ZipFile(path) as library:
        data=library.read('rmuc2027/full-map-collision.glb')
    for _,_,v,f,_ in build.parse(data):
        TriangleMesh(scene,(v-build.OFFSET).astype('f'),f.astype('i'))
    origins=np.c_[points,np.full(len(points),1.)].astype('f')
    down=np.zeros_like(origins)
    down[:,2]=-1
    return 1.-scene.run(origins,down,query='DISTANCE')


def verify():
    p,d=collision(True)
    base,_=collision(False)
    grid=base.m.hfield_data.reshape(1601,2801)
    np.testing.assert_allclose(grid,(field.terrain()-field.Z_BASE)/field.RANGE,atol=1e-7)
    diff=grid!=p.m.hfield_data.reshape(grid.shape)
    diff[1341:1550,1919:2034]=False  # separate red road deck
    diff[51:260,767:882]=False       # blue road deck
    diff[747:854,773:1196]=False
    diff[747:854,1605:2028]=False
    diff[np.ix_([746,854],[1013,1787])]=False  # rim nodes on descending edges
    for sign in (1,-1):
        diff[np.ix_(800+sign*np.arange(-319,-135),1400+sign*np.arange(-1368,-451))]=False
    assert not diff.any(), 'changed terrain outside collision slabs'
    assert len(p.surfaces)==25 and len(base.surfaces)==5
    assert p.m.geom('uc_red_deck').id in p.surfaces
    xy=samples()
    z=cad(xy)
    mask=np.array([0,1,0,0,0,0],dtype=np.uint8)
    down=np.array([0.,0.,-1.])
    ids=np.zeros(1,dtype=np.int32)
    found=set()
    out=np.empty_like(z,dtype=np.float64)
    for i,(x,y) in enumerate(xy):
        out[i]=1.-mj.mj_ray(p.m,d,np.array([x,y,1.]),down,mask,True,-1,ids)
        found.add(int(ids[0]))
        if abs(y)<.53 and 2.05<abs(x)<6.27:
            assert ids[0]!=p.floor_id, (x,y,'duplicate grid contact')
    assert len(found)==17,found  # 16 slabs and original grid at the perimeter
    err=np.abs(z-out)
    k=err.argmax()
    print(f'{len(xy)} rays, worst vertical error {1000*err[k]:.4f} mm at {xy[k]}')
    assert err[k]<.0012,(xy[k],z[k],out[k])
    print('PASS centre platform collision, crossfall, lip and grid seams')
    xs=np.r_[-13.691,-13.689,-11.101,-11.099,np.linspace(-13.68,-4.52,175),-4.511,-4.509]
    ys=np.r_[-3.201,-3.199,-3.101,-3.099,np.linspace(-3.19,-1.36,40),-1.351,-1.349]
    xy=np.stack(np.meshgrid(xs,ys),-1).reshape(-1,2)
    xy=np.concatenate([xy,-xy])
    z=cad(xy)
    heights=[]
    for x,y in xy:
        heights.append(1.-mj.mj_ray(p.m,d,np.array([x,y,1.]),down,mask,True,-1,ids))
        if 4.52<=abs(x)<=13.68 and 1.36<=abs(y)<=3.19:
            assert p.m.geom(ids[0]).name.startswith('uc_lane_')
    dz=np.abs(z-np.asarray(heights))
    print(f'{len(xy)} lane and seam rays, worst height error {1000*dz.max():.4f} mm')
    assert dz.max()<.0012, (xy[dz.argmax()],dz.max())
    # The two road interiors have the same profile, opposing normals in Y.
    xs=np.arange(5.20,6.33,.015)
    ys=np.arange(5.42,7.49,.015)
    xy=np.stack(np.meshgrid(xs,ys),-1).reshape(-1,2)
    xy=np.concatenate([xy,-xy])
    heights=[]
    for x,y in xy:
        heights.append(1.-mj.mj_ray(p.m,d,np.array([x,y,1.]),down,mask,True,-1,ids))
        assert p.m.geom(ids[0]).name==('uc_blue_deck' if y<0 else 'uc_red_deck')
    error=abs(cad(xy)-heights)
    print(f'{len(xy)} road rays, worst height error {1000*error.max():.4f} mm')
    assert error.max()<.0012,(xy[error.argmax()],error.max())


if __name__=='__main__':
    verify()
