"""Measured first 20 cm riser contact under continued W, no jump. Offline only."""
import numpy as np
import mujoco as mj
import json
from replay71 import ROOT, Preview7

class FirstContact:
    def __init__(self, s):
        self.hits=[]
        self.force=np.zeros(6)
        self.start=s.p.d.time
        self.edge=float(s.p.d.geom_xpos[s.p.step_id,0]-s.p.m.geom_size[s.p.step_id,0])
    def observe(self,p):
        if self.hits:return
        d,m=p.d,p.m
        for j,c in enumerate(d.contact):
            if p.step_id not in c.geom or c.dist>0:continue
            mj.mj_contactForce(m,d,j,self.force)
            if self.force[0]<=1:continue
            b=int(c.geom[1] if c.geom[0]==p.step_id else c.geom[0])
            gaps=[]
            for wheel in p.wheel_geoms:
                R,h=m.geom_size[wheel,:2]
                axis=d.geom_xmat[wheel].reshape(3,3)[0,2]
                span=R*np.sqrt(max(0.,1.-axis**2))+h*abs(axis)
                gaps.append(self.edge-d.geom_xpos[wheel,0]-span)
            self.hits.append(dict(part=m.geom(b).name,body=m.body(m.geom_bodyid[b]).name,kind=int(m.geom_type[b]),
                                  moving_wheel=b in p.wheel_geoms, f_n=float(self.force[0]),t=d.time-self.start,
                                  point=c.pos.tolist(),normal=c.frame[:3].tolist(),wheel_gap_m=gaps,
                                  measured_m=d.ten_length[:2].tolist(),vx_m_s=float(d.qvel[0])))
if __name__=='__main__':
    view=Preview7()
    rows=[]
    for h in (.18,.22,.26):
        for seed in (31,32,33):
            s=view.controller('9',seed)
            s.op.length=h
            for _ in range(180):s.tick()
            assert s.phase=='DRIVE' and not s.guard
            monitor=s.p.monitor=FirstContact(s)
            s.key('W')
            for _ in range(250):
                s.tick()
                if monitor.hits:break
            assert monitor.hits
            row=dict(h=h,seed=seed,edge=monitor.edge,**monitor.hits[0])
            print(h,seed,row['part'],row['point'][2],row['wheel_gap_m'],row['vx_m_s'],flush=True)
            rows.append(row)
    with (ROOT/'results/wall71.json').open('x') as f:json.dump(rows,f,indent=2,allow_nan=False)
