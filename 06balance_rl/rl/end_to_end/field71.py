"""Offline A/B counterfactual only. Replace the blue fortress collision in an in-memory model."""
import argparse
from functools import lru_cache
from unittest.mock import patch
import json, math, zipfile
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np
import replay71 as r
from rmuc2027 import field
from drive import ROOT

def fortress():
    # CAD node 60, south ramp, adjoining flanks, mirrored north face.
    levels=[(1.053375,-8.03689,-6.82081,-.02758),
            (.56547,-7.75524,-7.10246,.15),
            (.44164,-7.68391,-7.17391,.151)]
    v=[(x,sgn*y,z) for y,left,right,z in levels for x in (left,right) for sgn in (-1,1)]
    v+= [(-8.55775,0,0),(-6.29999,0,0),(-8.08185,0,.15),(-6.77585,0,.15),
         (-7.93891,0,.151),(-6.91891,0,.151)]
    return np.array(v)

@lru_cache(None)
def controller(kind):
    if kind=='grid':
        return r.Preview7().controller('F',31)
    original=field.configure
    def build(xml,*args,**kwargs):
        tree=original(xml,*args,**kwargs)
        mesh=fortress()
        assets=tree.find('asset')
        world=tree.find('worldbody')
        settings=dict(contype='2',conaffinity='1',priority='1',solref='.004 1',solimp='.50 .70 .0005')
        ET.SubElement(assets,'mesh',name='fort71',vertex=' '.join(map(str,mesh.ravel())))
        ET.SubElement(world,'geom',name='fort71',type='mesh',mesh='fort71',**settings)
        # Flat approach from edge of spawn lane to the ramp foot.
        if kind=='full':
            a=math.radians(1.5)
            y=-.675
            pos=(-7.43,y+.07*math.sin(a),y*math.tan(a)-.07*math.cos(a))
            ET.SubElement(world,'geom',name='flat71',type='box',pos=' '.join(map(str,pos)),
                          quat=f'{math.cos(a/2)} {math.sin(a/2)} 0 0',size=f'1.05 {.675/math.cos(a)} .07',**settings)
        return tree
    with patch.object(field,'configure',build):
        s=r.Preview7().controller('F',31)
    p=s.p
    g=p.m.hfield_data.reshape(1601,2801)
    y0,y1=(666,904) if kind=='full' else (696,904)
    # End the approach grid on its original shallow floor, just past the foot.
    if kind=='ramp':
        g[695,575:760]=(-1.05*math.tan(math.radians(1.5))-field.Z_BASE)/field.RANGE
    g[905,575:760]=(-1.05*math.tan(math.radians(1.5))-field.Z_BASE)/field.RANGE
    g[y0:y1+1,575:760]=(.07/field.RANGE)
    for name in (['fort71','flat71'] if kind=='full' else ['fort71']):
        i=p.m.geom(name).id
        p.surfaces.add(i)
        p.footing.surfaces.add(i)
    return s

Base=r.Contact
class Monitor(Base):
    def __init__(self):
        super().__init__()
        self.abnormal=0
        self.bad_impulse=self.wheel_peak=self.bad_peak=0.
        self.peak_where=None
        self.last=[]
        self.local_bad=0
        self.local_peak=0.
        self.local_impulse=0.
        self.local_time=0
        self.apex=False
    def observe(self,p):
        super().observe(p)
        bad=False
        if p.d.qpos[1]>0:self.apex=True
        local=False
        if not self.apex:self.local_time+=1
        for i,c in enumerate(p.d.contact):
            a,b=map(int,c.geom)
            normal=c.frame[:3]
            if b in p.surfaces:a,b,normal=b,a,-normal
            if a not in p.surfaces or c.dist>0 or b not in p.wheel_geoms:continue
            mj.mj_contactForce(p.m,p.d,i,self.force)
            f=float(self.force[0])
            if f<=1:continue
            self.wheel_peak=max(self.wheel_peak,f)
            if normal[2]<.8:
                bad=True
                if not self.apex:
                    local=True
                    self.local_peak=max(self.local_peak,f)
                    self.local_impulse+=f*p.m.opt.timestep
                self.bad_impulse+=f*p.m.opt.timestep
                if f>self.bad_peak:
                    self.bad_peak=f
                    self.peak_where=[round(float(p.d.time),6),p.m.geom(a).name,*c.pos.round(5),*normal.round(5)]
        self.abnormal+=int(bad)
        self.local_bad+=int(local)

def run(kind,dx=0.,dy=0.):
    s=controller(kind)
    with patch.object(r,'Contact',Monitor):
        out=r.run(s,dx=dx,dy=dy,details=True)
    m=s.p.monitor
    trace=np.array(out.pop('trace'))
    return dict(kind=kind,dx=dx,dy=dy,**out,wheel_peak=m.wheel_peak,bad_peak=m.bad_peak,
        bad_steps=m.abnormal,bad_impulse=m.bad_impulse,bad_at=m.peak_where,
        local_bad=m.local_bad,local_peak=m.local_peak,local_impulse=m.local_impulse,
        local_time=m.local_time,apex=m.apex,
        x_range=[float(trace[:,1].min()),float(trace[:,1].max())])

if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--tag',required=True)
    a=cli.parse_args()
    dest=ROOT/f'results/field71_{a.tag}.json'
    rows=[]
    for dx,dy in [(0.,0.),(-.02,0.),(.02,0.),(0.,-.015),(0.,.015),(-.01,.01),(.01,-.01)]:
        for kind in ('grid','ramp','full'):
            x=run(kind,dx,dy)
            print(kind,dx,dy,x['guard'],x['peak_tilt'],x['first'],x['ms'],x['end'],round(x['bad_peak'],2),x['bad_steps'],flush=True)
            rows.append(x)
    with dest.open('x') as f:
        json.dump(rows,f,indent=2,allow_nan=False)
