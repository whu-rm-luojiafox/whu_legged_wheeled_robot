"""V6.2 simulation route, with checked independent recovery weights."""
from functools import lru_cache
from hashlib import sha256
from pathlib import Path
import json
import numpy as np
from drive import ROOT
from drive6_runtime import ImpactDrive
from manual_prior import RAMP,CRUISE
from land_features62 import START, SPAN, WIDTH, GAIN, taper, mix, features
from rearm62 import rearm
from descent62 import extend_drop

@lru_cache(None)
def load_recovery(rel,digest):
    import onnxruntime as ort
    model=(ROOT/rel).resolve()
    if (Path(rel).anchor or not model.is_relative_to(ROOT) or
            sha256(model.read_bytes()).hexdigest()!=digest):
        raise ValueError('Wrong V6.2 landing checkpoint')
    opts=ort.SessionOptions()
    opts.intra_op_num_threads=1
    net=ort.InferenceSession(str(model),opts,providers=['CPUExecutionProvider'])
    if [(i.name,i.shape,i.type) for i in net.get_inputs()+net.get_outputs()]!=[
        ('proprio',[1,WIDTH],'tensor(float)'),('correction',[1,6],'tensor(float)')]:
        raise ValueError('Wrong landing contract')
    return net

class LandingDrive(ImpactDrive):
    rearm=staticmethod(rearm)
    def __init__(self,controller,path):
        super().__init__(controller,path)
        props=self.rough.get_modelmeta().custom_metadata_map
        self.recovery=load_recovery(props['recovery_path'],props['recovery_sha256'])
        self.combined=props.get('long_descent') in ('1','bounded')
        self.limit_drop=props.get('long_descent')=='bounded'
        self.split_absorb=props.get('split_absorb')=='1'
        self.late_prior=None
        self.late=False
        if 'late_prior' in props:
            fit=ROOT/'runs/land62_fit/prior.json'
            if sha256(fit.read_bytes()).hexdigest()!=props['late_prior']:raise ValueError('Wrong prior')
            self.late_prior=np.array(json.loads(fit.read_text())['params'],np.float32)
            self.late_prior[:,3:]=0.  # Only the feedback network commands asymmetric motion.
        self.land_count=0
        self.land_active=False
        self.land_last=-1
        self.land_obs=None
        self.land_scale=float(props['recovery_scale'])
        if not 0.<=self.land_scale<=1.:raise ValueError('Landing scale out of range')

    def landing_correction(self,u,on):
        if self.combined:u=extend_drop(self,u,on)
        s=self.owner
        t=s.index-1
        if (not on or not s.op.enabled or s.guard or s.phase not in ('JUMP','LAND')
                or s.chain_active or s.absorbing or s.mode not in (RAMP,CRUISE)
                or (s.button.repeat and not self.combined) or not START<=t<START+SPAN*2):
            self.land_active=False
            self.land_last=-1
            self.late=False
            return u
        if self.late_prior is not None and t==24:
            # Upper acceleration bound rejects the ordinary touchdown pulse.
            z=float(s.p.d.sensor('chassis_accel').data[2])
            self.late=bool(s.support.airborne and not s.support.fault and not s.support.landed and z<6.)
        # Keep the fast rolling absorb / rebound stroke intact. Only take
        # over from this mode when near-free fall persists past the stroke.
        if self.split_absorb and s.mode==RAMP and s.jump_speed>=1.70 and not self.late:
            self.land_active=False
            self.land_last=-1
            return u
        if t%2==0:
            if s.residual.obs[t//2]!=2.:raise RuntimeError('Stale jump observation')
            self.land_obs=features(s)
            y=self.recovery.run(['correction'],{'proprio':self.land_obs[None]})[0][0]
            if not np.isfinite(y).all() or np.max(np.abs(y))>1.0001:
                raise ValueError('Invalid landing output')
            if not self.land_active:self.land_count+=1
            self.land_active=True
            self.land_last=t
            k=(t-START)//2
            self.land_delta=np.array(mix(y*GAIN*taper(k)*self.land_scale))
            if self.late and 3<=k<9:
                self.land_delta+=np.array(mix(self.late_prior[k-3]))
        elif self.land_last!=t-1:
            self.land_active=False
            return u
        return u+self.land_delta
