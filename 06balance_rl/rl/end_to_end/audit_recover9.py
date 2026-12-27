"""Simulation-only manual regression. Touch observations never enter the controller."""
from argparse import ArgumentParser
import json
from unittest.mock import patch

import numpy as np

from check_drive6 import Score
import check_handoff6 as handoff
from drive import ROOT
from explore_perch8 import PreviewPerch
from explore_terrain8 import TerrainPreview
from recover9 import attach

# (label, course, height in cm, W release, tap 7 tick, body torque)
CASES = (
    ('front_flat_stop','L',19,100,None,0),
    ('front_flat_late','L',22,100,None,0),
    ('front_medium','=',19,110,None,0),
    ('front_edge','=',22,999,None,0),
    ('front_tall','=',32,110,None,0),
    ('drive_drop','/',32,110,None,0),
    ('jump_drop','O',22,90,70,0),
    ('jump_drop_late','O',22,120,100,0),
    ('jump_caught','9',22,170,150,0),
    ('jump_caught_late','9',22,175,155,0),
    ('jump_clean','9',22,180,160,0),
    ('pitch_low','1',19,0,None,-35),
    ('pitch_mid','1',22,0,None,-35),
    ('pitch_high','1',32,0,None,-35),
    ('severe','1',22,0,None,-45),
    ('flat','1',22,110,None,0),
)


class Track(Score):
    def __init__(self,s):
        super().__init__(s.p,'up10')
        self.recovery = getattr(s, 'recovery9', None)
        self.post_n = 0
        self.post_peak = 0.
        self.off = False
        self.off_samples = 0
        self.off_peak = 0.

    def observe(self,p):
        if self.off:
            self.off_samples += 1
            self.off_peak = max(self.off_peak,float(np.max(abs(p.d.actuator_force[:6]))))
        before=self.n
        peak=self.peak
        self.peak=0.
        super().observe(p)
        if self.recovery and self.recovery.attempts:
            self.post_n += self.n-before
            self.post_peak = max(self.post_peak,self.peak)
        self.peak=max(peak,self.peak)


def test(view,case,enabled,stop=None):
    label,course,h,release,jump,torque=case
    s=view.controller(course,31)
    if enabled:attach(s)
    s.op.length=h/100.
    for _ in range(125):s.tick()
    p=s.p
    score=p.monitor=Track(s)
    if not torque:s.key('W')
    path=[]
    states=[]
    guard=severe=False
    end=None
    off_start=None
    r=getattr(s,'recovery9',None)
    for i in range(540):
        if i==release:s.key('W',False)
        if i==jump:s.key('7')
        if jump is not None and i==jump+2:s.key('7',False)
        if torque:p.d.xfrc_applied[p.base,4]=torque if i<6 else 0.
        if r and stop and r.active and r.tick_count>=5 and off_start is None:
            s.key(stop)
            # Legacy power transitions clear the diagnostic slot.
            p.monitor=score
            off_start=i
            score.off=stop=='R'
        if off_start is not None and i>=off_start+25 and stop=='R':
            assert not s.op.enabled and not r.active and score.off_samples==400 and score.off_peak==0.
            s.key('R')
            s.tick()
            assert not r.active and r.attempts==0 and not s.button.down
            return dict(interrupt=stop,substeps=score.off_samples,off_peak_Nm=score.off_peak,phase_after_R=s.phase)
        s.tick()
        guard|=bool(s.guard)
        severe|=bool(s.severe)
        state=r.state if r else s.event
        if not states or states[-1][1]!=state:states.append([i,state])
        if r and r.reason=='upright' and end is None:end=i
        path.append((p.tilt(),float(p.d.qvel[0]),int(bool(s.footing.loaded)),score.n))
    if stop==' ':
        assert off_start is not None and not r.active and r.attempts==1
        return dict(interrupt='Space',attempts=r.attempts,reason=r.reason,phase=s.phase)
    if stop:raise AssertionError('No interrupt')
    tail=np.array(path[-25:])
    tilt=float(max(tail[:,0]))
    stable=bool(s.phase=='DRIVE' and not s.guard and s.op.enabled and not (r and r.active)
                and tilt<4. and max(abs(tail[:,1]))<.15 and tail[:,2].mean()>.8
                and tail[-1,3]==tail[0,3])
    result=dict(label=label,enabled=enabled,course=course,length_cm=h,release_w=release,
                tap_jump=jump,torque_Nm=torque,stable=stable,tail_tilt=round(tilt,3),
                body_ms=score.n*1.25,peak_N=round(score.peak,3),post_ms=score.post_n*1.25,
                post_peak_N=round(score.post_peak,3),guard=guard,severe=severe,
                final_guard=bool(s.guard),hops=s.button.count,states=states,recovered_at=end,
                attempts=r.attempts if r else 0,reason=r.reason if r else '',controllable=False)
    if label=='severe':
        assert s.guard and s.severe and not result['attempts']
        s.key('W')
        s.key('7')
        assert not s.op.held and not s.button.down
    if not stable:return result
    # Prove reverse motion and yaw response, then another stop. Neither a
    # reset nor an operator power cycle is allowed in this test.
    n=score.n
    speed=turn=0.
    for i in range(190):
        if i==0:s.key('S')
        if i==18:s.key('S',False)
        if i==83:s.key('A')
        if i==98:s.key('A',False)
        s.tick()
        if i<82:speed=min(speed,float(p.d.qvel[0]))
        else:turn=max(turn,float(p.d.sensor('chassis_gyro').data[2]))
    result.update(reverse_mps=round(speed,3),yaw_rps=round(turn,3),post_control_hit=score.n>n,
                  controllable=bool(speed<-.12 and turn>.3 and s.phase=='DRIVE' and
                    not s.guard and p.tilt()<4 and abs(p.d.qvel[0])<.15 and score.n==n))
    return result


def jumps(view):
    def scene(model,ticks,course='1'):
        s=attach(view.controller(course,31))
        s.configure_drive()
        for _ in range(65):s.tick()
        if ticks:s.key('W')
        for _ in range(ticks):s.tick()
        return s
    with patch.object(handoff,'scene',scene):
        return [handoff.jump(view.model,*case) for case in (
            ('tap_still',0,1),('tap_accel',36,1),('tap_cruise',150,1),
            ('release_W',150,1,1,6),('release_air',61,15),('hold_still',0,130,3),
            ('hold_moving',150,130,3),('double',61,33,2,33,'T'))]


if __name__=='__main__':
    parser=ArgumentParser()
    parser.add_argument('--tag',required=True)
    parser.add_argument('--terrain',action='store_true')
    args=parser.parse_args()
    output=ROOT/f'results/recover9_{args.tag}.json'
    if output.exists():raise FileExistsError(output)
    view=TerrainPreview() if args.terrain else PreviewPerch()
    rows=[]
    for case in CASES:
        for flag in (False,True):
            row=test(view,case,flag)
            rows.append(row)
            print(*(row[k] for k in ('label','enabled','attempts','tail_tilt','stable','controllable','post_peak_N')),flush=True)
    checks=[test(view,CASES[12],True,key) for key in ('R',' ')]
    jumping=jumps(view)
    print(checks,[(r['label'],r['ok']) for r in jumping],flush=True)
    with output.open('x') as f:
        json.dump(dict(model=str(view.model.relative_to(ROOT)),cases=rows,interrupt=checks,
                       jump=jumping),f,indent=2,allow_nan=False,default=float)
