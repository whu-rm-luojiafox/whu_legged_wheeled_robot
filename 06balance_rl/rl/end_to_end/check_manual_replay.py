"""Offline, approximate recreation of the 58.64 s incident on course F.

The trace rounds coordinates and omits passive joint angles, transverse speed,
the driving controller history and solver warm-start. Rebuild the linkage from
equality constraints ONCE at initialization. All later states are native
MuJoCo integration from real key inputs. Nearby cases use normal spawn and
settling without reconstructing any logged state.
"""
import argparse
import hashlib
import json
import re
from concurrent.futures import ProcessPoolExecutor
from unittest.mock import patch

import mujoco as mj
import numpy as np

from check_manual_routes import Case, ContactLog
from drive import ROOT, DT
from live_control import SPAWNS
from manual_live import ManualLive, selected_manual

TRACE = ROOT/'results/v3_user_211025/last_contact.json'
LOG = json.loads(TRACE.read_text(encoding='utf-8'))
BEFORE = next(i for i,r in enumerate(LOG) if r['mode']=='JUMP')-1
PRESS = next(i for i,r in enumerate(LOG) if '+7' in r['keys'])


def restore(s, i=BEFORE):
    """Reconstruct a single recorded state, not an action or planned path."""
    p=s.p
    d=p.d
    r=LOG[i]
    d.qpos[:3]=r['xyz']
    g=r['gravity']
    angles=np.array([r['yaw'],np.arcsin(g[0]),np.arctan2(g[2],g[1])])
    mj.mju_euler2Quat(d.qpos[3:7],angles,'zyx')
    d.qpos[p.qp]=r['joints']
    d.qvel[:2]=r['vx']*np.array([np.cos(r['yaw']),np.sin(r['yaw'])])
    lo,hi=(i-1,i) if i else (i,i+1)
    d.qvel[2]=(LOG[hi]['xyz'][2]-LOG[lo]['xyz'][2])/DT
    d.qvel[3:6]=r['gyro']
    d.qvel[p.qv]=r['rates']
    dep=np.setdiff1d(np.arange(6,p.m.nv),p.qv)
    neq=3*p.m.neq
    for _ in range(7):
        mj.mj_forward(p.m,d)
        J=d.efc_J.reshape(-1,p.m.nv)[:neq]
        d.qpos[dep+1]-=np.linalg.lstsq(J[:,dep],d.efc_pos[:neq],rcond=None)[0]
    d.qvel[dep]-=np.linalg.lstsq(J[:,dep],J@d.qvel,rcond=None)[0]
    p.envelope.update()
    mj.mj_forward(p.m,d)
    if np.max(np.abs(d.efc_pos[:neq]))>1e-6:
        raise ArithmeticError('Closed linkage did not converge')
    s.op.length=s.op.height=r['height']
    s.driver.clear(0.,r['height'])


def configuration(i, model, broad=False):
    if i<2:
        s=ManualLive('F',manual_path=model)
        restore(s,BEFORE if i==0 else 0)
        # The trace starts at 18.55 cm during the return to 17 cm.
        if i==1:
            s.op.length=LOG[PRESS-1]['height']
            for _ in range(PRESS-1):
                s.tick()
        return s,('recorded_prelaunch' if i==0 else 'recorded_key'),1.,100.
    r=LOG[PRESS-1]
    rng=np.random.default_rng(81103+i)
    x,y=r['xyz'][:2]+rng.uniform(-.18,.18,size=2)
    yaw=rng.uniform(-np.pi,np.pi) if broad else r['yaw']+rng.uniform(-.35,.35)
    mu,gas=float(rng.uniform(.92,1.08)),float(rng.uniform(97,103))
    with patch.dict(SPAWNS,{'F':(x,y,yaw)}):
        s=ManualLive('F',seed=77+i,friction=mu,manual_path=model)
    s.p.m.actuator_biasprm[6:8,0]=gas
    s.op.length=(.17,.22,.28)[(i-2)%3]
    for _ in range(100):
        s.tick()
    return s,'nearby',mu,gas


def trial(job):
    i,model=job[:2]
    s,label,mu,gas=configuration(i,model,broad=(len(job)>5 and job[5]))
    if len(job)>2 and job[2]:
        from landing_feedback import Feedback
        s.feedback=Feedback(ROOT/job[2]) if job[2]!='off' else None
    if len(job)>3 and job[3] is not None:s.feedback.roll_gain=job[3]
    if len(job)>4 and job[4] is not None:s.feedback.cushion=job[4]
    p=s.p
    d=p.d
    score=ContactLog(p,Case(label,'F'),0,None)
    start=d.qpos[:3].copy()
    row=dict(case=label,id=i,mu=mu,gas=gas,xyz=start.tolist(),tilt=p.tilt(),
             yaw=float(s.op.yaw),height=s.op.height,roll=float(d.xmat[p.base,7]),
             axle_dz_mm=round(1e3*float(np.ptp(d.xpos[p.wheels,2])),4),
             joints=d.qpos[p.qp].tolist(),rates=d.qvel[p.qv].tolist())
    substep=p.substep
    def observer():
        substep()
        score.observe(p)
    s.key('7')
    if not i:s.key('7',False)
    t0=recovered=None
    partial=[]
    with patch.object(p,'substep',observer):
        for tick in range(220):
            if i and tick==10:s.key('7',False)
            s.tick()
            if s.button.count==1 and t0 is None:t0=tick
            if s.event=='BALANCED' and recovered is None:recovered=tick
            if t0 is not None and tick-t0 in (0,8,17,22,26,28,34,40,56):
                j=tick-t0
                partial.append(dict(tick=j,tilt=round(p.tilt(),3),
                                    logged_tilt=LOG[BEFORE+1+j]['tilt']))
            if score.tilt>50:break
    row.update(score.result(p,0.))
    if recovered is None:row['fail'].append('recovery')
    if s.button.count!=1:row['fail'].append('command_count')
    row.update(ok=not row['fail'],started=t0,recovered=recovered,samples=partial,
               displacement_m=round(float(np.linalg.norm(d.qpos[:2]-start[:2])),4),
               final_phase=s.phase,final_event=s.event)
    return row


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--tag',default='active')
    parser.add_argument('--model',help='Relative to 06 root, else use selected ONNX')
    parser.add_argument('--landing',help='Test landing ONNX relative to 06 root, or off')
    parser.add_argument('--workers',type=int,default=3)
    parser.add_argument('--cushion',type=float,nargs=2)
    parser.add_argument('--roll-gain',type=float)
    parser.add_argument('--broad-yaw',action='store_true',help='Use random headings over the entire circle')
    parser.add_argument('--offset',type=int,default=0)
    parser.add_argument('--nearby',type=int,default=12)
    args=parser.parse_args()
    if not re.fullmatch(r'[a-zA-Z0-9_-]+',args.tag) or args.nearby<0:
        parser.error('Invalid tag or nearby count')
    model=ROOT/args.model if args.model else selected_manual()
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        rows=list(pool.map(trial,[(i,model,args.landing,args.roll_gain,args.cushion,args.broad_yaw) for i in ([0,1] if not args.offset else [])+list(range(2+args.offset,2+args.offset+args.nearby))]))
    for r in rows:
        print(r['id'],r['case'],r['height'],r['started'],r['part'],r['hit_s'],
              r['peak_tilt'],r['final_tilt'],r['fail'])
    body=sum(x['body'] for x in rows)
    ok=sum(x['ok'] for x in rows)
    from landing_feedback import selected_feedback
    doc=dict(active_manifest=json.loads((ROOT/'rl/manual.json').read_text(encoding='utf8')),
             broad_yaw=args.broad_yaw,cushion=args.cushion,roll_gain=args.roll_gain,offset=args.offset,landing=args.landing or str(selected_feedback()),model=str(model),sha256=hashlib.sha256(model.read_bytes()).hexdigest(),
             trace_sha256=hashlib.sha256(TRACE.read_bytes()).hexdigest(),
             source=TRACE.relative_to(ROOT).as_posix(),approximate=True,
             description=__doc__,passed=ok,total=len(rows),body=body,rows=rows)
    dest=ROOT/f'results/replay_{args.tag}.json'
    dest.write_text(json.dumps(doc,indent=2,allow_nan=False),encoding='utf-8')
    print(dest.name,ok,'/',len(rows),'body',body)


if __name__=='__main__':
    main()
