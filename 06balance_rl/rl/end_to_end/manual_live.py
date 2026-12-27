"""V4 keyboard controller. No map queries, contact flags or world position in decisions."""
from dataclasses import dataclass
from functools import lru_cache
import hashlib,json
import numpy as np
from drive import ROOT,R
from live_control import Live,DEFAULT
from manual_prior import (REST,RAMP,CRUISE,LAUNCH,RECOVER,NIN,HISTORY,WIDTH,
                          SEGMENTS,LIMITS,reference)
from manual_support import Support
from landing_feedback import Feedback,selected_feedback
from rolling_jump import rolling_ready,standing_ready
from step_skill import StepPolicy,selected_step,frame,network

@dataclass
class ManualButton:
    down:bool=False
    count:int=0
    repeat:bool=False
    def reset(self):
        self.down=self.repeat=False
        self.count=0
    def release(self):
        self.down=self.repeat=False

def selected_manual():
    cfg=json.loads((ROOT/'rl/manual.json').read_text(encoding='utf-8'))
    path=ROOT/cfg['path']
    if hashlib.sha256(path.read_bytes()).hexdigest()!=cfg['sha256']:
        raise ValueError('Manual jump model checksum mismatch')
    return path

@lru_cache(None)
def impact_params():
    x=np.asarray(json.loads((ROOT/'rl/manual.json').read_text())['early_impact']['params'])
    if x.shape!=(15,) or not np.isfinite(x).all():raise ValueError('Bad landing parameters')
    return x

def absorb(p):
    """CEM fit for abrupt early loading during acceleration. Body signals only."""
    x=impact_params()
    c,e,w=x[:9].reshape(-1,3).T.copy()
    pitch=-p.d.xmat[p.base,6]+.04
    rate=p.d.sensor('chassis_gyro').data[1]+.7
    w[:2]+=np.clip(x[11:].reshape(2,2)@[pitch,rate],-6.,6.)
    return np.repeat(np.stack([c+e,w,c-e]*2,1),3,axis=0),x[10],x[9]

class Residual:
    def __init__(self,path):
        self.net=network(str(path),NIN)
        self.hist=np.zeros((HISTORY,WIDTH),np.float32)
        self.obs=np.zeros(NIN,np.float32)
    def command(self,p,t,v,mode,request,turn,prior):
        self.hist[:-1]=self.hist[1:]
        self.hist[-1,:8]=frame(p,v)
        self.hist[-1,8:]=p.d.sensor('chassis_gyro').data[[0,2]]*.35
        if not t:self.hist[:]=self.hist[-1]
        if t%2==0:
            k=t//2
            self.obs[:SEGMENTS]=0.
            self.obs[k]=2.
            self.obs[SEGMENTS:-4]=self.hist.ravel()
            self.obs[-4:]=[v/2.2,request/2.2,turn*.5,mode-1.]
            a=self.net.run(['correction'],{'proprio':self.obs[None,:]})[0][0]
            if not np.isfinite(a).all():raise ValueError('Nonfinite manual jump output')
            c,e,w=a*LIMITS[k]
            self.delta=np.array([c+e,w,c-e]*2)
        return prior+self.delta

# Only trim the loaded stroke while the speed ramp is settling.
def transition_trim(p,op):
    m=p.d.xmat[p.base]
    gyro=p.d.sensor('chassis_gyro').data
    q=p.d.qpos[p.qp].reshape(2,3).mean(0)
    slip=op.speed-R*p.d.qvel[p.qv[1::3]].mean()
    if ('W' not in op.held or op.spin or op.held.intersection(('A','S','D','Q','E','X','C'))
        or abs(op.height-.22)>.002 or abs(op.speed-op.drive_speed)>.009
        or op.speed<1.98 or op.speed>2.21 or abs(op.turn)>.05
        or abs(m[7])>.025 or m[8]<.99 or not -.011<m[6]<.052
        or abs(gyro[0])>.48 or abs(gyro[2])>.38 or abs(gyro[1])>.11
        or not -.10<slip<.44 or not -.275<q[0]<.03 or abs(q[2]-q[0]-.875)>.035):
        return None
    if m[6]<-.002:
        if slip>=-.021 or gyro[1]<-.005:return None
        return float(np.interp(-slip,[.020,.035,.055,.070,.085],[0.,.30,.68,1.04,1.15]))
    return float(np.interp(q[0],[-.26,-.25,-.24,-.225,-.20,-.16,-.12,-.09,-.05,.03],
                           [.82,1.,1.23,1.5,1.98,2.56,2.82,3.03,3.,3.])
                 -np.interp(slip,[.14,.23,.33,.41],[0.,.18,.58,.94]))

class ManualLive(Live):
    """The old Live remains available for explicit comparison only."""
    def __init__(self,*args,manual_path=None,use_feedback=True,**kwargs):
        super().__init__(*args,**kwargs)
        self.button=ManualButton()
        self.support=Support()
        self.residual=Residual(manual_path or selected_manual())
        aux=selected_feedback() if use_feedback else None
        self.feedback=Feedback(aux) if aux else None
        if aux:
            spec=json.loads((ROOT/'rl/manual.json').read_text(encoding='utf-8'))['stationary']
            if 'cushion' in spec:
                self.feedback.cushion=np.array(spec['cushion'],dtype=float)
                if self.feedback.cushion.shape!=(2,) or not np.isfinite(self.feedback.cushion).all():
                    raise ValueError('Invalid touchdown calibration')
            if 'push' in spec:
                self.feedback.push=np.array(spec['push'],dtype=float)
                if self.feedback.push.shape!=(16,) or not np.isfinite(self.feedback.push).all():
                    raise ValueError('Invalid push calibration')
        self.pending_repeat=False
        self.tilt_ticks=0
        self.absorbing=False
        self.motion=False
        self.since_launch=0
        self.preparing=0
        self.legacy_step=selected_step()

    def power(self):
        self.motion=False
        self.support.reset()
        self.tilt_ticks=self.since_launch=0
        self.absorbing=False
        self.pending_repeat=False
        self.button.reset()
        super().power()

    def key(self,key,down=True):
        if key=='R':
            if down:self.power()
            return
        if key=='7':
            if not down:
                self.button.release()
                if self.phase=='PRELOAD' and self.pending_repeat:self.cancel_ready()
                return
            if self.button.down:return
            if self.driver is None:
                self.message('Recovery test only   |   1 for manual driving')
                return
            if self.phase!='DRIVE' or not self.op.enabled or self.guard or self.cooldown:
                self.message('7 unavailable   |   wait for balance')
                return
            self.button.down=self.button.repeat=True
            self.button.count=0
            self.request(False)
            return
        if key==' ' and down:
            self.button.release()
            self.op.stop()
            if self.phase=='PRELOAD':self.cancel_ready()
            return
        if not down:
            self.op.release(key)
            if key in ('Q','E') and self.op.spin==(1 if key=='Q' else -1):self.op.spin=0
            return
        if self.guard or self.phase not in ('DRIVE','PRELOAD','JUMP','LAND'):return
        if key=='SHIFT':self.op.held.add(key)
        elif key in ('X','C'):
            if self.phase=='DRIVE' and key not in self.op.held:
                self.op.press(key)
                self.op.held.add(key)
        elif key=='Z':
            self.op.held.difference_update(('X','C'))
            self.op.length=DEFAULT
        elif key in ('W','S','A','D','Q','E'):
            if key!='W':
                self.button.repeat=False
                if self.phase=='PRELOAD':self.cancel_ready()
            self.op.press(key)

    def cancel_ready(self):
        self.phase='DRIVE'
        self.motion=self.pending_repeat=self.button.repeat=False
        self.event='CANCELLED'
        self.message('Jump cancelled')

    def request(self,repeat):
        self.key_time=self.p.d.time
        self.pending_repeat=repeat
        self.preparing=0
        self.phase='PRELOAD'
        self.event='PREPARE'
        self.notice_ticks=0
        self.op.held.difference_update(('X','C'))
        self.saved_length=self.op.length
        self.jump_time=self.lift_time=None
        self.motion=False
        self.support.reset()

    def launch_mode(self):
        p,op=self.p,self.op
        m=p.d.xmat[p.base]
        gyro=p.d.sensor('chassis_gyro').data
        if m[8]<.99 or abs(gyro[0])>.48 or abs(gyro[2])>.38 or abs(op.turn)>.06:return None
        if self.pending_repeat and self.absorbing and rolling_ready(p,op):return RAMP
        if self.pending_repeat:
            q=p.d.qpos[p.qp].reshape(2,3).mean(0)
            v=p.d.qvel[p.qv].reshape(2,3).mean(0)
            if 'W' in op.held:
                if not (-.012<m[6]<-.004 and abs(gyro[1])<.04 and max(abs(v[[0,2]]))<.32):return None
            elif abs(m[6])>.003 or abs(q[2]-.61)>.013 or abs(q[0]+.25)>.013:return None
        if standing_ready(p,op):return REST
        if not self.pending_repeat and rolling_ready(p,op):return RAMP
        if not self.pending_repeat and transition_trim(p,op) is not None:return CRUISE
        wheel=R*p.d.qvel[p.qv[1::3]].mean()
        if ('W' in op.held and abs(op.height-.22)<.002 and abs(op.speed-op.drive_speed)<.01
                and abs(wheel-op.speed)<.095 and -.018<m[6]<-.002 and abs(gyro[1])<.095):
            return CRUISE
        return None

    def start_motion(self,mode):
        self.mode=mode
        self.absorbing=False
        self.jump_speed=self.op.speed
        self.targets=reference(mode,self.jump_speed)
        self.trim=transition_trim(self.p,self.op) if mode==CRUISE and not self.pending_repeat else None
        if self.trim is not None:self.targets[:9,1::3]+=self.trim
        self.skill=StepPolicy(self.legacy_step,self.jump_speed,.22) if mode==CRUISE else None
        self.phase=self.event='JUMP'
        self.button.count+=1
        self.jump_time=self.p.d.time
        self.launch_z=self.wheel_bottom  # diagnostics only
        self.peak=self.index=0
        self.motion=True
        self.since_launch=0
        self.driver.clear()
        self.support.reset()
        self.footing.reset()             # diagnostics only
        self.pending_repeat=False

    def command_input(self):
        op=self.op
        op.drive_speed=2.2 if 'SHIFT' in op.held else 2.
        speed=op.drive_speed*(int('W' in op.held)-int('S' in op.held))
        turn=2.*(int('A' in op.held)-int('D' in op.held))
        if op.spin:speed,turn=0.,8.*op.spin
        return speed,turn

    def drive_tick(self):
        op,d=self.op,self.driver
        if d is None:return op.tick()  # archived self-righting tests 2..6
        speed,turn=self.command_input()
        if self.phase=='LAND' and self.absorbing:
            # Complete the impact response before allowing renewed acceleration.
            speed=turn=0.
        if self.phase=='DRIVE':
            direction=int('X' in op.held)-int('C' in op.held)
            if direction and abs(op.length-op.height)<.00151:
                op.length=float(np.clip(op.length+.0015*direction,.17,.34))
        length=.22 if self.phase in ('LAND','PRELOAD') else op.length
        # Once the wheels have landed, hold the new encoder position. Tracking
        # wheel rotation accumulated in the air makes a standing repeat drift.
        if (not getattr(self,'hold_touchdown_ref',False) and self.phase=='LAND'
                and self.mode==REST and self.index>=LAUNCH+RECOVER//2
                and self.support.landed and d.active and speed==turn==0.):
            d.ref=self.p.d.qpos[self.p.qp[1::3]].mean()
        # Brake only on operator stop. Take over with a lower reference after
        # the airborne interval. No velocity clamp or surface classification.
        if (self.motion and self.mode==CRUISE and self.phase in ('LAND','DRIVE')
                and self.since_launch<125 and speed==0. and turn==0.):
            if not d.active:d.start_speed=max(0.,d.start_speed-.45)
            elif d.speed>.03:d.speed=max(.03,d.speed-.030)
        u=d.step(self.p,(speed,turn,length),self.last_u if d.active else None)
        op.speed,op.turn,op.height=d.speed,d.turn,d.height
        op.heading=op.target_heading=d.heading
        op.ref=d.ref
        return u,True

    def command(self):
        p,op=self.p,self.op
        if self.phase not in ('DRIVE','PRELOAD','JUMP','LAND') or self.recheck is not None:
            return super().command()  # existing enable and self-righting procedures
        speed,turn=self.command_input()
        if self.phase=='DRIVE':
            if self.guard or not self.motion or not self.button.down or not self.button.repeat:
                return self.drive_tick()
            if not self.support.ready or self.cooldown:return self.drive_tick()
            self.request(True)
        if self.phase=='PRELOAD':
            if self.guard or op.spin or speed<0 or abs(turn)>.05 or self.preparing>=140 or p.d.xmat[p.base,8]<.94:
                self.cancel_ready()
                op.stop()
                return self.drive_tick()
            # Retain the operator's height for restoration after recovery.
            restore=op.length
            op.length=DEFAULT
            mode=self.launch_mode()
            op.length=restore
            if mode is None:
                self.preparing+=1
                return self.drive_tick()
            self.start_motion(mode)
        t=self.index
        if (t==20 and self.mode==RAMP and self.jump_speed>=1.70
                and self.support.landed and not self.support.fault):
            self.absorbing=True
            self.phase='LAND'
            self.event='ABSORB'
            self.cushion,v,h=absorb(p)
            self.driver.clear(v,h)
        if self.absorbing:
            i=t-20
            self.index+=1
            if i<len(self.cushion):return self.cushion[i],True
            return self.drive_tick()
        if t<LAUNCH:
            prior=self.targets[t]
            if self.skill is not None:prior=self.skill.command(p,t,prior)
        else:
            if t==LAUNCH:
                self.phase='LAND'
                self.event='RECOVER'
                self.driver.clear(self.jump_speed,.25 if self.mode==CRUISE else .24)
            prior,_=self.drive_tick()
        if t<LAUNCH+RECOVER:
            u=self.residual.command(p,t,self.jump_speed,self.mode,speed,turn,prior)
            if self.mode==REST and self.feedback is not None:
                u=self.feedback.apply(p,t,self.residual,u)
        else:u=prior
        self.index+=1
        return u,True

    def tick(self):
        self.cooldown=max(0,self.cooldown-1)
        self.notice_ticks=max(0,self.notice_ticks-1)
        self.last_u,on=self.command()
        self.footing.frame_run=0
        p=self.p
        p.advance(self.last_u,on)
        m=p.d.xmat[p.base]
        if self.motion:
            self.since_launch+=1
            self.support.update(p.d.sensor('chassis_gyro').data,[-m[6],m[8],m[7]],
                                p.d.qpos[p.qp],p.d.qvel[p.qv],accel=p.d.sensor('chassis_accel').data)
            if self.phase=='LAND' and self.index>=LAUNCH+RECOVER:
                recovered=self.support.ready and (not self.absorbing or
                        (abs(self.op.speed)<.01 and max(abs(p.d.qvel[p.qv[1::3]]))*R<.12
                         and abs(m[6])<.016))
                if recovered:
                    self.phase='DRIVE'
                    self.event='BALANCED'
                    self.skill=None
                elif self.since_launch>=125:
                    self.phase='DRIVE'
                    self.event='UNCONFIRMED'
                    self.button.repeat=False
                    self.skill=None
                    self.motion=False
                    self.message('Landing not confirmed   |   repeat stopped')
            # World-space telemetry is never consumed by the command path.
            if self.since_launch<=LAUNCH+RECOVER:
                z=self.wheel_bottom-self.launch_z
                if self.lift_time is None and z>.005:self.lift_time=p.d.time
                self.peak=max(self.peak,z)
        if self.phase in ('DRIVE','PRELOAD','LAND'):
            self.tilt_ticks=self.tilt_ticks+1 if m[8]<.955 else 0
            if self.tilt_ticks>=8 and self.driver is not None:
                self.guard=True
                self.button.repeat=False
                self.op.stop()
                self.message('Excess tilt   |   R to disable')
        return self.last_u,on
