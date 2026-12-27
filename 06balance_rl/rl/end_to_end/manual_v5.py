"""Manual V5. All runtime decisions are from operator commands, IMU and encoders."""
from functools import lru_cache
import hashlib,json
import numpy as np
from drive import ROOT,R
from arena import Arena
from manual_live import ManualLive
from manual_prior import CRUISE
from chain5 import ChainMixin
from drop_features5 import STEPS,WIDTH,features,correction
from righting5 import begin_deep

class Arena5(Arena):
    tunnel_geometry=True

@lru_cache(None)
def cruise_params():
    x=json.loads((ROOT/'rl/cruise5.json').read_text())['cushion']
    if len(x)!=5 or not np.isfinite(x).all() or not (15<=x[0]<x[1]<=28 and
            abs(x[2])<=.17 and abs(x[3])<=.21 and abs(x[4])<=8.):
        raise ValueError('Invalid cruise calibration')
    return x

@lru_cache(None)
def drop_policy():
    import onnxruntime as ort
    cfg=json.loads((ROOT/'rl/drop5.json').read_text(encoding='utf8'))
    path=ROOT/cfg['path']
    if hashlib.sha256(path.read_bytes()).hexdigest()!=cfg['sha256']:
        raise ValueError('Descent checkpoint mismatch')
    opts=ort.SessionOptions()
    opts.intra_op_num_threads=1
    net=ort.InferenceSession(str(path),opts,providers=['CPUExecutionProvider'])
    if net.get_inputs()[0].shape!=[1,WIDTH] or net.get_outputs()[0].shape!=[1,6]:
        raise ValueError('Unexpected descent policy dimensions')
    return net

class ManualV5(ChainMixin,ManualLive):
    cruise_assist=True
    version='manual5'
    arena_type=Arena5
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        self.drop_net=drop_policy()
        self.reset_transitions()
    def reset_transitions(self):
        self.unloaded=self.upright=self.drop_count=self.drop_delay=0
        self.drop_index=-1
        self.severe=False
        self.recent_imu=[]
        self.impact_response=False
    def power(self):
        self.reset_transitions()
        super().power()
    def enable(self):
        if begin_deep(self):return
        super().enable()
        hook=getattr(self.driver,'rearm',None)
        if hook is not None:hook(self)
    def request(self,repeat):
        self.unloaded=0
        self.impact_response=False
        super().request(repeat)
    def key(self,key,down=True):
        if down and key=='7':
            if self.guard:
                self.message('Tilt lock   |   R to disable, then R to recover')
                return
            if self.drop_index>=0:
                self.message('7 blocked   |   descent recovery')
                return
        super().key(key,down)

    def command(self):
        p=self.p
        if self.drop_index>=0 and (self.phase!='DRIVE' or not self.op.enabled or self.guard):
            self.drop_index=-1
        # Simulation candidates may end the launch reference on estimated
        # touchdown. No state reset, repeated request or forced balance flag.
        handoff=getattr(self.driver,'landing_handoff',None)
        if self.phase=='JUMP' and handoff is not None:
            handoff()
        u,on=super().command()
        if self.cruise_assist and on and self.phase=='JUMP' and self.mode==CRUISE:
            t=self.index-1
            if t==5:
                roll=p.d.xmat[p.base,7]
                gyro=p.d.sensor('chassis_gyro').data
                self.impact_response=(.012<abs(roll)<.065 and gyro[1]<-1.
                        and len(self.recent_imu)>=3 and
                        all(np.sign(roll)*row[-1]>.010 for row in self.recent_imu[-3:]))
            if self.impact_response:
                if 5<=t<9:u=u+np.array([.096,0.,.096]*2)
                low,high,c,e,w=cruise_params()
                if low<=t<high:u=u+np.array([c+e,w,c-e]*2)
        if self.drop_index>=0 and on and self.phase=='DRIVE':
            k=self.drop_index//2
            if not self.drop_index%2:
                x=features(self.driver.frames,k)
                y=self.drop_net.run(['correction'],{'proprio':x[None]})[0][0]
                if not np.isfinite(y).all():raise ValueError('Nonfinite descent output')
                self.drop_delta=correction(y,k)
            u=u+self.drop_delta
            self.drop_index+=1
            if self.drop_index>=2*STEPS:
                self.drop_index=-1
                self.drop_delay=20
                self.event='CHECK_SUPPORT'
        feedback=getattr(self.driver,'landing_correction',None)
        if feedback is not None:u=feedback(u,on)
        return u,on

    def tick(self):
        before=self.phase
        result=super().tick()
        if self.driver is None or self.phase not in ('DRIVE','PRELOAD','JUMP','LAND'):
            self.unloaded=0
            return result
        p=self.p
        up=p.d.xmat[p.base,8]
        rates=p.d.qvel[p.qv]
        gyro=p.d.sensor('chassis_gyro').data
        z=float(p.d.sensor('chassis_accel').data[2])
        if self.phase=='DRIVE' and before in ('RISE','RIGHTING'):
            self.event='DRIVING'
        if self.phase=='JUMP' and self.support.landed:
            self.event='TOUCHDOWN'
        if self.event=='CHECK_SUPPORT' and up>.99 and 6.<z<14. and np.linalg.norm(gyro)<.6:
            self.event='DRIVING'
        self.recent_imu.append((up,z,*gyro,p.d.xmat[p.base,7]))
        self.recent_imu=self.recent_imu[-5:]
        if self.guard or self.tilt_ticks:
            self.severe|=bool(up<.70)
        else:
            self.severe=False
        if self.guard:
            self.drop_index=-1
            quiet=(self.phase=='DRIVE' and up>.998 and 7.<z<13. and np.linalg.norm(gyro)<.22
                   and abs(self.op.speed)<.015 and abs(self.op.turn)<.015
                   and np.max(abs(rates[1::3]))*R<.09
                   and np.max(abs(rates[[0,2,3,5]]))<.4)
            self.upright=self.upright+1 if quiet else 0
            if self.upright>=25 and not self.severe:
                self.guard=False
                self.upright=self.unloaded=0
                self.motion=False
                self.button.release()
                self.op.stop()
                self.cooldown=12
                self.event='REARMED'
                self.message('Upright   |   press drive keys again')
            return result
        self.drop_delay=max(0,self.drop_delay-1)
        # Require sustained unloading. Never generate a jump request on a drop.
        eligible=(self.phase==before=='DRIVE' and self.op.enabled and self.driver.active
                  and self.drop_index<0 and not self.drop_delay and not self.cooldown and
                  self.op.speed>.6 and abs(self.op.turn)<1.6 and up>.95)
        self.unloaded=self.unloaded+1 if eligible and z<6.6 else 0
        if self.unloaded>=3 or (self.unloaded>=2 and z<2.75):
            # An optional trial driver can ask for more evidence after a bump.
            # The original H5 and V6 drivers keep their existing timing.
            defer=getattr(self.driver,'defer_descent',None)
            if defer is not None and defer(self.unloaded):
                return result
            self.drop_index=self.unloaded=0
            self.drop_count+=1
            self.motion=False
            self.button.repeat=False
            self.event='DESCENT'
        return result
