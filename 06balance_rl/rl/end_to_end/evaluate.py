"""Native MuJoCo replay, independent of the MJLab training reward."""


import math
import sys
from pathlib import Path

import mujoco as mj
import numpy as np


HERE = Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent))
from paths import RL
from chassis import Plant
from operator_control import Operator



def trial(session,height,seed,step=False):
    rng=np.random.default_rng(seed)
    plant=Plant(height=.20 if step else 0,edge=1.05,gas_springs=True)
    if seed:
        pitch=rng.uniform(-.055,.055)
        plant.d.qpos[3:7]=[math.cos(pitch/2),0,math.sin(pitch/2),0]
        plant.d.qvel[4]=rng.uniform(-.24,.24)
        mj.mj_forward(plant.m,plant.d)
    op=Operator(plant,session)
    for _ in range(round(abs(height-.25)*100)):
        op.press('X' if height>.25 else 'C')
    pause=200 if not seed else int(rng.integers(110,220))
    stages=[('settle',pause),('forward',400 if step else 200)]
    if not step: stages.extend([('reverse',250),('stop',200)])
    row=dict(height=height,seed=seed,step=step,stages={})
    top_frames=0
    peak_tilt=0.
    contact=False
    height_error=1.
    speed_error=2.
    for name,count in stages:
        if name=='forward': op.press('W')
        if name=='reverse':
            op.release('W')
            op.press('S')
        if name=='stop': op.release('S')
        tail=[]
        stage_peak=0.
        for k in range(count):
            plant.advance(*op.tick())
            tilt=math.degrees(math.acos(np.clip(plant.d.xmat[plant.base,8],-1,1)))
            stage_peak=max(stage_peak,tilt)
            top_frames=top_frames+1 if plant.on_top() else 0
            contact=plant.other_contact()
            height_error=float(np.abs(plant.d.ten_length[:2]-height).max())
            error=abs(plant.d.qvel[0]-op.speed)
            tail.append((plant.d.qvel[0],error,height_error,tilt))
            if (not step and contact) or tilt>45 or (step and top_frames>=50):
                break
        values=np.array(tail[-50:]).mean(0)
        row['stages'][name]=dict(ticks=k+1,tilt_deg=round(stage_peak,2),
                                 tail_vx=round(values[0],3),tail_v_error=round(values[1],3),
                                 tail_length_error_m=round(values[2],3),tail_tilt_deg=round(values[3],2))
        peak_tilt=max(peak_tilt,stage_peak)
        if k+1<count or (contact and not step): break
    row['on_top_1s']=top_frames>=50
    row['contact_at_end']=bool(contact)
    row['passed']=bool(row['on_top_1s'] if step else (
        'stop' in row['stages'] and not contact and peak_tilt<=12
        and all(v['tail_v_error']<(.09 if key in ('settle','stop') else .15)
                and v['tail_length_error_m']<=.025 and v['tail_tilt_deg']<3
                for key,v in row['stages'].items())))
    return row
