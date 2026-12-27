"""V6 is a simulation-only DRIVE replacement. Keep V5 in charge of skills."""
from hashlib import sha256
from pathlib import Path
from weakref import proxy
from functools import lru_cache
from drive import Drive, selected, R

class TrialDrive(Drive):
    def __init__(self, controller, path):
        super().__init__(path)
        self.owner = proxy(controller)
        self.rough = self.net
        self.h5 = controller.driver.net
        meta = self.rough.get_modelmeta().custom_metadata_map
        if (self.h != 5 or controller.driver.h != 5 or
                meta.get('base_sha256') != sha256(selected().read_bytes()).hexdigest()):
            raise ValueError('V6 was trained against a different H5 base')
        self.using_trial = False

    def step(self, p, reference, previous=None, noise=None):
        s = self.owner
        # Only select a graph. The encoder buffer, reference ramps and last
        # applied actions stay continuous when a skill changes ownership.
        # Preserve H5 during initial settling, low-speed handling and reverse.
        # speed is the ramped operator reference, never simulator velocity.
        self.using_trial = (self.active and self.speed > .6
                            and s.phase == 'DRIVE' and s.op.enabled and not s.guard
                            and s.drop_index < 0 and not s.drop_delay and not s.cooldown
                            and not (s.motion and s.button.repeat and s.button.down))
        self.net = self.rough if self.using_trial else self.h5
        return super().step(p, reference, previous, noise)

class ImpactDrive(TrialDrive):
    """Debounce unloading just after a measured upward impact while driving."""
    def clear(self, speed=0., height=.25):
        super().clear(speed,height)
        self.recent_bump = 0
        self.deferred = 0
        self.twisted = False

    def step(self,p,reference,previous=None,noise=None):
        u=super().step(p,reference,previous,noise)
        if not self.using_trial:
            self.recent_bump=0
        else:
            self.recent_bump=max(self.recent_bump-1,0)
            f=self.frames[-1]
            z=float(p.d.sensor('chassis_accel').data[2])
            # Require simultaneous evidence from acceleration and pitch or
            # wheel speed. No altitude, distance, map, or contact features.
            if z>13. and (f[1]>.65 or f[16]-.034*(f[11]+f[14])>.35):
                self.recent_bump=9
        return u

    def landing_handoff(self):
        from manual_prior import RAMP, LAUNCH
        s=self.owner
        # RAMP already has a separate higher-speed absorption and rebound.
        # Only shorten its open-loop tail after a confirmed, disturbed landing.
        if (s.mode!=RAMP or s.chain_active or s.jump_speed>=1.70 or s.guard
                or not s.op.enabled or s.support.fault or not s.support.airborne
                or not s.support.landed or not 20<=s.index<LAUNCH):
            return
        _,pitch,yaw=s.p.d.sensor('chassis_gyro').data
        # A counterrotating or snagged wheel is not a rolling landing.
        # Latch the veto for this launch even if the wheel rebounds next tick.
        left,right=R*s.p.d.qvel[s.p.qv[1::3]]
        self.twisted |= bool(min(left,right)<0. or abs(left-right)>.65 or abs(yaw)>1.25)
        if not self.twisted and (abs(yaw)>.45 or pitch>1.2):
            s.index=LAUNCH

    def defer_descent(self,unloaded):
        # A continued loss of load always hands over to descent. The V5 tilt
        # guard, power-off and explicit jump request keep their own priority.
        wait=self.using_trial and self.recent_bump>0 and unloaded<6
        if wait:self.deferred+=1
        return wait

@lru_cache(maxsize=16)
def routing(path):
    route=Drive(path).net.get_modelmeta().custom_metadata_map.get('route')
    return route or 'forward-drive'

def trial_drive(controller, path):
    if Path(path).resolve() == selected().resolve():
        return controller.driver
    mode=routing(path)
    if mode=='landing62':
        from landing62 import LandingDrive
        return LandingDrive(controller,path)
    if mode in ('impact-aware-v1','impact-aware-v2'):
        return ImpactDrive(controller,path)
    if mode!='forward-drive':
        raise ValueError('Unknown V6 routing')
    return TrialDrive(controller,path)
