"""V11 simulation-only jump / guard arbitration. No contact truth or map queries."""
import numpy as np
from drive import R

REST_HEIGHT=.22

def attach(s):
    if s.driver is None:return s
    if hasattr(s,'landing11'):raise ValueError('Duplicate landing controller')
    s.hold_touchdown_ref=True
    s.landing11='IDLE'
    s.rise_quiet11=None
    old_power=s.power
    def power():
        s.saved_length=s.op.length=REST_HEIGHT
        old_power()
        s.saved_length=s.op.length=REST_HEIGHT
        s.landing11='IDLE'
        s.rise_quiet11=None
    s.power=power

    r=s.recovery9
    original=r.tick0
    def tick():
        # Runs after the 50 Hz estimator and before recovery arbitration.
        was=s.phase
        result=original()
        if not s.op.enabled:
            s.landing11='IDLE'
            return result
        if s.guard and (s.perch.armed or s.perch.lowering):
            # A failed climb can enter the guard after policy handoff, while
            # the descent was paused at its high reference waiting for quiet.
            s.perch.finish('aborted','guard')
            s.saved_length=s.op.length=REST_HEIGHT
        # During a rear-fold lift the wheels can rotate in the air. Capture
        # one new idle position only after the balance driver has settled.
        if was=='RISE' and s.phase=='DRIVE' and getattr(s,'rearm7_tag','')=='rear_fold11':
            s.rise_quiet11=0
        if s.rise_quiet11 is not None:
            p=s.p
            if (s.phase!='DRIVE' or s.guard or s.op.held or s.button.down or s.perch.armed
                    or s.drop_index>=0 or r.active or s.cooldown==0):
                s.rise_quiet11=None
            else:
                quiet=(p.d.xmat[p.base,8]>.998 and 7.<p.d.sensor('chassis_accel').data[2]<13.
                       and np.linalg.norm(p.d.sensor('chassis_gyro').data)<.22
                       and max(abs(p.d.qvel[p.qv[1::3]]))*R<.10)
                s.rise_quiet11=s.rise_quiet11+1 if quiet else 0
                if s.rise_quiet11>=5:
                    s.op.ref=s.driver.ref=float(p.d.qpos[p.qp[1::3]].mean())
                    s.rise_quiet11=None
        if s.phase in ('JUMP','PRELOAD'):
            s.landing11='TOUCH' if s.support.landed else 'PENDING'
        if s.phase=='LAND':
            s.landing11='TOUCH' if s.support.landed else 'PENDING'
        timed_out=was=='LAND' and s.phase=='DRIVE' and s.event=='UNCONFIRMED'
        locked=s.phase=='LAND' and s.guard and s.support.landed
        if timed_out or locked:
            # Leave the balance driver, its history and wheel anchor intact.
            # A failed attitude check must never arm another jump.
            s.phase='DRIVE'
            s.landing11=('FAULT' if s.support.fault else
                         'UNSTABLE' if s.support.landed else 'NO_TOUCH')
            if s.landing11=='UNSTABLE':
                s.event='LAND_UNSTABLE'
                r.unconfirmed=False
                s.message('Touchdown detected | waiting for balance')
            s.guard=True
            s.upright=0
            s.skill=s.stroke=None
            s.motion=s.absorbing=s.pending_repeat=False
            s.button.release()
            s.op.stop()
            s.saved_length=s.op.length=REST_HEIGHT
        elif was=='LAND' and s.phase=='DRIVE' and s.event=='BALANCED':
            s.landing11='BALANCED'
        if s.landing11=='FAULT':
            s.guard=s.severe=True
            s.upright=0
        elif s.phase=='DRIVE' and not s.guard and s.event=='REARMED':
            s.landing11='REARMED'
        return result
    r.tick0=tick
    return s
