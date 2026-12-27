"""V7 native simulator. No course, world position or contact truth as policy inputs."""
import numpy as np

from drive import R, ROOT
from manual_v5 import ManualV5
from manual_prior import REST, RAMP, CRUISE, reference
from step_skill import frame, network
from support7 import Support7Mixin
from landing7 import Landing7Mixin
from stroke7 import planned, history, SCALE, NIN, SPAN
from pitch7 import trim
from early7 import early_handoff
from tall7 import feedback as tall_feedback


class Stroke:
    def __init__(self,s,mode,model,gain):
        self.path=planned(mode,s.op.height,s.op.speed,accelerating=True,compact=True)
        self.entry_speed=s.op.speed
        self.prefix=len(self.path)-8
        self.hist=history(s.driver.frames,s.op.speed)
        self.obs=np.zeros(NIN,np.float32)
        self.obs[-4:]=[s.op.speed/2.2,(s.op.height-.22)*8,mode-1,s.command_input()[0]/2.2]
        self.net=network(str(model),NIN)
        self.k=0
        self.gain=gain
        self.trace=None
        self.pitch_trim=0.
        self.early=False
        self.paired=None
        self.slip_trim=0.
        if mode==CRUISE and self.prefix==0 and s.op.height<=.21 and s.paired_trim:
            entry=R*s.p.d.qvel[s.p.qv[1::3]].mean()
            self.slip_trim=float(np.clip((entry-s.op.speed)*50.,-1.2,0.))

    def target(self,s):
        k=self.k
        self.hist[:-1]=self.hist[1:]
        self.hist[-1,:8]=frame(s.p,self.entry_speed)
        self.hist[-1,8:]=s.p.d.sensor('chassis_gyro').data[[0,2]]*.35
        self.obs[:SPAN]=0.
        self.obs[min(k,SPAN-1)]=2.
        self.obs[SPAN:-4]=self.hist.ravel()
        y=self.net.run(['correction'],{'proprio':self.obs[None]})[0][0]
        if not np.isfinite(y).all() or np.max(abs(y))>1.00001:
            raise ValueError('Invalid V7 takeoff output')
        c,e,w=y*SCALE*self.gain
        if s.pitch_feedback:
            if k==self.prefix and self.prefix==14 and s.paired_trim:
                self.paired=tall_feedback(s)
                self.pitch_trim=self.paired[0]
            if k==self.prefix+4:
                self.pitch_trim=self.paired[1] if self.paired is not None else trim(s)+self.slip_trim
        w+=self.pitch_trim
        self.trace=y.tolist()
        self.k+=1
        return self.path[k]+np.array([c+e,w,c-e]*2)


class ManualV7(Support7Mixin,Landing7Mixin,ManualV5):
    stroke=None
    pitch_feedback=True
    paired_trim=True
    gain7=1.
    model7=ROOT/'runs/launch7_b/step_40.onnx'
    wait7=''

    def power(self):
        self.stroke=None
        self.wait7=''
        super().power()

    def request(self,repeat):
        self.stroke=None
        self.wait7=''
        super().request(repeat)

    def custom_mode(self):
        op,p=self.op,self.p
        rate=p.d.sensor('chassis_gyro').data
        m=p.d.xmat[p.base]
        w=p.d.qvel[p.qv].reshape(2,3)
        wheel=w[:,1].mean()*R
        self.wait7='posture'
        if (m[8]<.99 or abs(m[7])>.024 or abs(rate[0])>.48 or abs(rate[2])>.38
            or abs(rate[1])>.20 or abs(op.turn)>.06 or np.max(abs(w[:,[0,2]]))>1.2
            or abs(w[0,1]-w[1,1])>4. or self.support.fault):
            return None
        # Do not reverse a rapid compression in a single frame. Keep driving
        # toward the selected height while the two leg rates settle.
        ramping=op.speed<op.drive_speed-.005
        if (ramping and np.mean(w[:,0]-w[:,2])<-.30) or (self.pending_repeat and abs(m[6])>.012):
            return None
        self.wait7='speed'
        if not self.command_input()[0]:
            if abs(op.speed)<.01 and abs(wheel)<.12 and abs(m[6])<.03:
                return REST
        elif 'W' in op.held:
            if (.83<=op.speed<op.drive_speed-.005 and .005<m[6]<.075
                    and .16<op.speed-wheel<.85):
                return RAMP
            if abs(op.speed-op.drive_speed)<.01 and abs(wheel-op.speed)<.10 and abs(m[6])<.025:
                if op.speed>2.1 and (m[6]>.015 or abs(wheel-op.speed)>.09):
                    self.wait7='boost settling'
                    return None
                return CRUISE
        return None

    def _keep_driving(self):
        # Keep the requested leg length even during a transient speed/tilt wait.
        d,op=self.driver,self.op
        u=d.step(self.p,(*self.command_input(),op.length),self.last_u if d.active else None)
        op.speed,op.turn,op.height=d.speed,d.turn,d.height
        op.heading=op.target_heading=d.heading
        op.ref=d.ref
        return u,True

    def command(self):
        # Repeated requests still require the original settled/armed handshake.
        if (self.phase=='DRIVE' and self.motion and self.button.down and self.button.repeat
                and self.support.ready and self.op.enabled and not self.guard and not self.cooldown
                and abs(self.op.length-.22)>=.002):
            self.request(True)
        if self.phase=='PRELOAD':
            speed,turn=self.command_input()
            invalid=(not self.op.enabled or self.guard or self.op.spin or speed<0 or
                     abs(turn)>.05 or self.preparing>=140 or self.p.d.xmat[self.p.base,8]<.94)
            # An ordinary repeat can start from the existing landing posture.
            # Use the settled-repeat guard here, even if the saved drive height
            # is different. A new, standalone tap still uses the current stroke.
            nominal=(abs(self.op.height-.22)<.002 and
                     (self.pending_repeat or abs(self.op.length-.22)<.002))
            if not invalid and not nominal:
                choice=self.custom_mode()
                if choice is None:
                    self.preparing+=1
                    return self._keep_driving()
                self.stroke=Stroke(self,choice,self.model7,self.gain7)
                self.start_motion(choice)
                if choice==RAMP and self.stroke.prefix:
                    self.jump_speed=min(2.2,self.jump_speed+.03*(self.stroke.prefix+2))
                    self.targets=reference(choice,self.jump_speed)
                self.wait7=''
        if early_handoff(self):
            self.stroke.early=True
        a=self.stroke
        if (a is not None and self.phase=='JUMP' and self.op.enabled and not self.guard
                and not self.chain_active and a.k<len(a.path)):
            if a.k>=a.prefix:
                # Advance the old residual history and landing phase clocks
                # continuously. Only the first eight launch targets are replaced.
                base,on=super().command()
                if not on:
                    self.stroke=None
                    return base,on
            return a.target(self),True
        return super().command()
