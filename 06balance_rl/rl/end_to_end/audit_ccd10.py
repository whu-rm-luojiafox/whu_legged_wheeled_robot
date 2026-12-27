"""One-step and full-run replay of the F roller/step CCD anomaly. CPU only."""
import copy
from hashlib import sha256
import json
from unittest.mock import patch

from audit_climb10 import ac, audit, ROOT
import mujoco as mj
import numpy as np
import rollers10

SOURCES=ROOT/'results/skills10_integrated1.json'
REPORT=ROOT/'results/ccd10_pair.json'
VARIANTS={'multi35':(True,35,1e-6),'single35':(False,35,1e-6),
          'multi100':(True,100,1e-6),'multi100_tight':(True,100,1e-8),
          'multi35_tight':(True,35,1e-8)}
FLAG=int(mj.mjtDisableBit.mjDSBL_MULTICCD)
GEOM='roller_corner_rear_left'
TIME=7.435

def options(m,variant):
    multi,iterations,tolerance=VARIANTS[variant]
    m.opt.disableflags=(m.opt.disableflags & ~FLAG) | (0 if multi else FLAG)
    m.opt.ccd_iterations=iterations
    m.opt.ccd_tolerance=tolerance

def state_id(m,d):
    spec=mj.mjtState.mjSTATE_INTEGRATION
    a=np.empty(mj.mj_stateSize(m,spec))
    mj.mj_getState(m,d,a,spec)
    return sha256(a.tobytes()).hexdigest()

def inspect(m,d,step):
    """Copy all dynamic state, then advance exactly one 1.25 ms physics substep."""
    before=state_id(m,d)
    states={}
    for variant in VARIANTS:
        work=copy.copy(d)
        assert state_id(m,work)==before
        options(m,variant)
        step(m,work)
        points=[]
        net=np.zeros(3)
        for j,c in enumerate(work.contact):
            geoms=[m.geom(g).name for g in c.geom]
            if set(geoms)!={GEOM,'step'}:continue
            force=np.zeros(6)
            mj.mj_contactForce(m,work,j,force)
            sign=1. if geoms[0]==GEOM else -1.
            normal=sign*c.frame[:3]
            # Load is expressed on the step. Both contact frames are in world axes.
            world=sign*force[:3]@c.frame.reshape(3,3)
            net+=world
            center=work.geom_xpos[m.geom(GEOM).id]
            offset=c.pos-center
            vel=np.empty(6)
            mj.mj_objectVelocity(m,work,mj.mjtObj.mjOBJ_GEOM,m.geom(GEOM).id,vel,0)
            speed=vel[3:]+np.cross(vel[:3],offset)
            points.append(dict(pos_m=c.pos.tolist(),dist_mm=1000.*c.dist,
                               normal_to_step=normal.tolist(),center_to_contact_mm=(1000.*offset).tolist(),
                               normal_dot_offset_mm=float(1000.*normal@offset),
                               closing_speed_mps=float(normal@speed),force_on_step_N=world.tolist(),
                               normal_N=float(force[0])))
        states[variant]=dict(end_s=float(work.time),points=points,
            net_force_on_step_N=net.tolist(),net_force_magnitude_N=float(np.linalg.norm(net)),
            body_acceleration_mps2=work.qacc[:3].tolist())
    options(m,'multi35')
    assert state_id(m,d)==before
    return dict(start_s=float(d.time),dt_s=m.opt.timestep,state_sha256=before,variants=states)

def main():
    source=json.loads(SOURCES.read_bytes())
    sample=next(x for x in source['F'] if x['case'][0]==813175)
    case=tuple(sample['case'])
    drive=source['config']['drive']
    assert sha256((ROOT/drive['path']).read_bytes()).hexdigest()==drive['sha256']
    geometry=rollers10.config()
    # Pin XML settings on every construction for consistent pre-key initialisation.
    geometry.update(single_ccd=False,ccd_iterations=35,ccd_tolerance=1.e-6)
    data=dict(source=SOURCES.name,case=case,drive=drive,climb=source['config']['climb'],
              mujoco=mj.__version__,geometry=geometry,changed_after_initialization=VARIANTS,
              setting_order=['multiccd','ccd_iterations','ccd_tolerance'],geom=GEOM,trajectories={})
    original=ac.scenario
    step=mj.mj_step
    for variant in VARIANTS:
        def scenario(*args,**kwargs):
            s=original(*args,**kwargs)
            options(s.p.m,variant)
            return s
        def replay(m,d,*args,**kwargs):
            if variant=='multi35' and abs(d.time-TIME)<1.e-7:
                assert 'same_state' not in data
                data['same_state']=inspect(m,d,step)
            return step(m,d,*args,**kwargs)
        with patch.object(rollers10,'config',lambda:dict(geometry)), patch.object(ac,'scenario',scenario), patch.object(mj,'mj_step',replay):
            row=audit(case,None,'guides',drive['path'])
        data['trajectories'][variant]=row
        print(variant,row['peak_N'],row['impulse_Ns'],row['recovered'],flush=True)
    assert abs(data['trajectories']['multi35']['peak_N']-sample['peak_N'])<.1
    for variant,v in data['same_state']['variants'].items():
        print(variant,[(round(pt['normal_N'],2),round(pt['normal_dot_offset_mm'],2),round(pt['closing_speed_mps'],3)) for pt in v['points']])
    if REPORT.exists():
        old=json.loads(REPORT.read_bytes())
        if old.get('source')!=SOURCES.name or old.get('case')!=list(case):
            raise FileExistsError(REPORT)
    REPORT.write_text(json.dumps(data,allow_nan=False,default=float,indent=2),encoding='utf-8')

if __name__=='__main__':main()
