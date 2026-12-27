"""Native ablation for softer extension before stationary touchdown.
Procedural 10 mm grid only, no RMUC cells, trace initializations or obstacle cues.
"""
import argparse, json, math
from concurrent.futures import ProcessPoolExecutor
from unittest.mock import patch
import xml.etree.ElementTree as ET
import mujoco as mj
import numpy as np
import arena
from drive import ROOT
from manual_live import ManualLive
from manual_prior import REST
from manual_support import Support
from bank_incline import SLOPE

def mesh(xml):
    a=ET.SubElement(xml,'asset')
    ET.SubElement(a,'hfield',name='slope',nrow='401',ncol='401',size='2 2 3.8 .2')
    xml.find("worldbody/geom[@name='floor']").attrib.update(contype='0',conaffinity='0')
    ET.SubElement(xml.find('worldbody'),'geom',name='mat',type='hfield',hfield='slope',pos='0 0 -.24',
                  contype='2',conaffinity='1',priority='1',solref='.004 1',solimp='.50 .70 .0005')
    for k in ('link_007','link_014'):
        xml.find(f".//body[@name='{k}']/geom[@type='cylinder']").set('priority','2')
    return xml

def init():
    global sim,bank
    old=arena.chassis.model_xml
    with patch.object(arena.chassis,'model_xml',lambda x:mesh(old(x))):sim=ManualLive('1')
    sim.feedback.cushion=None
    p=sim.p
    h=np.arange(-200,201)*.01*math.tan(SLOPE)
    p.m.hfield_data[:]=np.repeat((h+.24)/3.8,401)
    p.floor_id=p.m.geom('mat').id
    p.surfaces={p.floor_id}
    p.field='synthetic'
    p.footing=None
    with np.load(ROOT/'runs/incline_starts.npz') as z:bank=dict(z)

def test(job):
    idx,params=job
    s=sim;p=s.p;d=p.d
    rng=np.random.default_rng(9038+idx)
    p.m.actuator_biasprm[6:8,0]=rng.uniform(97,103)
    p.m.geom_friction[:,0]=rng.uniform(.9,1.1)
    mj.mj_resetDataKeyframe(p.m,d,0)
    d.qpos[:]=bank['q'][idx];d.qvel[:]=bank['v'][idx]
    d.ctrl[:6]=bank['last'][idx]
    p.envelope.update();mj.mj_forward(p.m,d)
    s.op.speed=s.op.turn=0.;s.op.length=s.op.height=.22
    s.guard=False;s.tilt_ticks=0;s.start_motion(REST)
    for t in range(18):s.tick()
    rec=(d.qpos.copy(),d.qvel.copy(),d.qacc_warmstart.copy(),s.residual.hist.copy(),d.ctrl.copy(),d.time)
    func=s.feedback.apply
    out=[]
    for a,b,c in params:
        d.qpos[:],d.qvel[:],d.qacc_warmstart[:],s.residual.hist[:],d.ctrl[:],d.time=rec
        p.envelope.update();mj.mj_forward(p.m,d)
        s.phase='JUMP';s.index=18;s.guard=False;s.motion=True;s.driver.clear()
        s.op.turn=s.op.speed=0.;s.op.height=s.op.length=.22
        s.support=Support();s.support.airborne=True
        s.since_launch=18;s.tilt_ticks=0
        def apply(p,t,base,u):
            v=func(p,t,base,u)
            if 18<=t<24:
                e=a if t<21 else b
                common=c if t>=21 else 0.
                v+=np.array([common+e,0.,common-e]*2)
            return v
        s.feedback.apply=apply
        peak=omega=0.
        for t in range(18,47):
            s.tick()
            peak=max(peak,p.tilt())
            omega=max(omega,abs(d.qvel[3])+.3*abs(d.qvel[5]))
            if peak>30 or p.other_contact():break
        out.append([float(p.other_contact() or peak>25),peak,omega,p.tilt()])
        s.feedback.apply=func
    return out
if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--n',type=int,default=48)
    cli.add_argument('--tag',default='touchdown_grid')
    args=cli.parse_args()
    params=[(a,b,0.) for a in (0.,.055,.11,-.055) for b in (0.,-.055,-.11,-.165,.055)]
    ids=[i for i in range(256) if i%4!=0][:args.n]
    with ProcessPoolExecutor(max_workers=5,initializer=init) as pool:
        rows=np.array(list(pool.map(test,[(i,params) for i in ids])))
    means=rows.mean(0)
    for x,m in zip(params,means):print(x,*m.round(3))
    (ROOT/f'results/{args.tag}.json').write_text(json.dumps(dict(params=params,means=means.tolist(),ids=ids)))
