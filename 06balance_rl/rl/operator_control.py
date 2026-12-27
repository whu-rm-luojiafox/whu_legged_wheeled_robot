"""Keyboard commands, setpoint smoothing and local or USB policy inference."""
import math
import numpy as np
from paths import RL
from chassis import DT, RADIUS

def wrap(a):
    return math.atan2(math.sin(a),math.cos(a))


class Operator:
    def __init__(self,plant,session=None,*,hil=None):
        self.plant=plant
        self.hil=hil
        if session is None and hil is None:
            import onnxruntime as ort
            options=ort.SessionOptions()
            options.intra_op_num_threads=1
            output=RL/'end_to_end'/'run'
            policy=output/(output/'preview.txt').read_text(encoding='ascii').strip()
            session=ort.InferenceSession(str(policy),sess_options=options,providers=['CPUExecutionProvider'])
        self.session=session
        self.power_on_input=('mode4_blend' if hil is not None else
                             session.get_modelmeta().custom_metadata_map.get('power_on_observation'))
        self.power_on_ticks=0
        self.gated=hil is None and self.session.get_inputs()[0].shape[1]==36
        self.fall_state=np.zeros(11,dtype=np.float32)
        self.held=set()
        self.enabled=True
        self.heading=self.yaw
        self.target_heading=self.heading
        self.length=self.height=.25
        self.speed=self.turn=0.
        self.velocity_frame=False
        self.frame_speed=0.
        self.track_frame=False
        self.settle_sign=0.
        self.drive_speed=.52
        self.steer_speed=.75
        self.spin_speed=1.25
        self.accel=.6
        self.turn_accel=2.
        self.spin=0
        self.mode=0
        self.age=0.
        self.stable=0
        self.ref=self.wheel_angle

    @property
    def yaw(self):
        rotation=self.plant.d.xmat[self.plant.base]
        return math.atan2(rotation[3],rotation[0])

    @property
    def wheel_angle(self):
        return float(self.plant.d.qpos[self.plant.qp[[1,4]]].mean())

    def stop(self):
        self.held.clear()
        self.spin=0
        self.target_heading=self.heading

    def press(self,key):
        if key=='R':
            self.stop()
            rot=self.plant.d.xmat[self.plant.base]
            if rot[8]<.65 and not self.mode:
                self.mode=2 if abs(rot[7])>.6 else 1
                self.fall_state=self.recovery_features()
                if self.mode==2 and rot[7]<0:
                    self.mode=3
                self.enabled=True
            else:
                self.enabled=not self.enabled
                self.mode=0
            self.age=0.
            self.stable=0
            self.ref=self.wheel_angle
            self.heading=self.target_heading=self.yaw
            self.speed=self.turn=0.
            self.power_on_ticks=100 if self.enabled and self.power_on_input and not self.mode else 0
        elif key==' ':
            self.stop()
        elif self.enabled:
            if key in ('W','S'):
                self.spin=0
                self.target_heading=self.heading
                self.held.add(key)
            elif key in ('A','D'):
                self.held.add(key)
            elif key in ('Q','E'):
                direction=1 if key=='Q' else -1
                self.spin=0 if self.spin==direction else direction
                self.target_heading=self.yaw if self.spin else self.heading
                self.held.difference_update(('W','S','A','D'))
            elif key in ('X','C'):
                self.length=round(float(np.clip(self.length+(.01 if key=='X' else -.01),.17,.34)),2)
            elif key=='Z':
                self.length=.25

    def release(self,key):
        self.held.discard(key)

    def recovery_features(self):
        p=self.plant
        rot=p.d.xmat[p.base]
        legs=p.d.qpos[p.qp[[0,2,3,5]]]
        return np.asarray([-rot[6],rot[7],rot[8],*np.sin(legs),*np.cos(legs)],dtype=np.float32)

    def tick(self):
        p=self.plant
        if not self.enabled:
            return np.zeros(6),False
        rot=p.d.xmat[p.base]
        gyro=p.d.sensor('chassis_gyro').data
        if self.mode:
            self.stable=self.stable+1 if rot[8]>.92 and abs(gyro[1])<2. else 0
            if self.stable>=4:
                self.mode=0
                self.heading=self.target_heading=self.yaw
                self.ref=self.wheel_angle
        self.height+=float(np.clip(self.length-self.height,-.0015,.0015))
        steer=self.steer_speed*(int('A' in self.held)-int('D' in self.held))
        self.heading=wrap(self.heading+DT*steer)
        turn=self.spin_speed*self.spin if self.spin else steer
        self.turn+=float(np.clip(turn-self.turn,-DT*self.turn_accel,DT*self.turn_accel))
        self.target_heading=wrap(self.target_heading+DT*self.turn) if self.spin else self.heading
        error=wrap(self.target_heading-self.yaw)
        target=self.drive_speed*(int('W' in self.held)-int('S' in self.held))*max(0.,math.cos(error))
        previous_speed=self.speed
        self.speed+=float(np.clip(target-self.speed,-DT*self.accel,DT*self.accel))
        if previous_speed!=0. and self.speed==0.:
            # Rebase the odometry target at the end of a commanded stop.
            self.ref=self.wheel_angle
        if self.velocity_frame:
            if self.speed!=0.:self.settle_sign=0.
            elif previous_speed!=0.:self.settle_sign=math.copysign(1.,previous_speed)
            if self.settle_sign:
                speed_meas=RADIUS*p.d.qvel[p.qv[[1,4]]].mean()
                if speed_meas*self.settle_sign<.06:
                    self.ref=self.wheel_angle
                    self.settle_sign=0.
        self.ref+=self.speed*DT/RADIUS
        obs=np.array([-rot[6],rot[8],rot[7],*gyro,*p.d.qpos[p.qp],*p.d.qvel[p.qv],
                      self.height,self.ref,self.speed,error,self.turn,self.age,self.mode],dtype=np.float32)
        # On straight ground, a common forward velocity changes neither pitch
        # nor wheel position error. Let the actor see only the residual velocity
        # and restore the common wheel rate just once after inference.
        boost=0.
        if self.velocity_frame and not self.gated and self.hil is None:
            measured=float(p.d.qvel[p.qv[[1,4]]].mean())*RADIUS
            feed=self.speed-float(np.clip(self.speed,-.52,.52))
            floor=measured-float(np.clip(measured,-.62,.62))
            # Filter the encoder correction to ignore wheel spin in the air.
            self.frame_speed+=float(np.clip(floor-self.frame_speed,-.055,.055))
            boost=self.frame_speed if self.track_frame and abs(self.frame_speed)>abs(feed) and feed*self.frame_speed>=0 else feed
            obs[20]=np.clip(self.speed-boost,-.52,.52)
            obs[[13,16]]-=boost/RADIUS
        if self.gated:
            obs=np.concatenate((obs,self.fall_state))[None,:]
        else:
            obs=obs[None,:]
        if self.power_on_ticks:
            obs[0,24]=4.+min(1.,self.power_on_ticks/25) if self.power_on_input=='mode4_blend' else 4.
            self.power_on_ticks-=1
        if self.mode:
            self.age+=DT
        if self.hil is not None:
            return self.hil.infer(obs[0]),True
        u=self.session.run(['motor_targets'],{'observation':obs})[0][0]
        if boost:u[1::3]+=boost/RADIUS
        return u,True
