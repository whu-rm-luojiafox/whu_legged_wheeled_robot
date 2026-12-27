"""Output-shaft estimates, separate from the legacy plant. No hardware I/O."""
from dataclasses import dataclass
import math

P19=3591/187
XROLL=268/17
K=XROLL/P19
RAD=math.pi/30
# 04 profile, C620 packet units per requested N m and protocol bound.
CAN_PER_NM=2598.20
WHEEL_COMMAND_MAX=min(6.3,16384/CAN_PER_NM)


@dataclass(frozen=True)
class Motors:
    joint_volts:int=24
    joint_command:float=18.
    # Efficiency *relative to the original P19*, not an absolute gearbox efficiency.
    gearbox_factor:float=1.

    def __post_init__(self):
        if self.joint_volts not in (24,48) or not 0<self.gearbox_factor<=1 or not 0<self.joint_command<=18:
            raise ValueError('Unsupported drivetrain')

    @property
    def hip(self):
        # Estimating the motoring envelope by interpolation between rated and
        # no-load speed. Braking has its own direction and is still current limited.
        rated,free=(100,168) if self.joint_volts==24 else (200,335)
        return self.joint_command,20.,rated*RAD,free*RAD

    @property
    def wheel(self):
        # DJI M3508 P19 + C620 24 V table, transferred to the XROLL shaft.
        # Stall and continuous figures are separate. No extra 19:1 reduction.
        k=K*self.gearbox_factor
        return min(WHEEL_COMMAND_MAX,4.5*k),3*k,469*RAD/K,482*RAD/K

    def channels(self):
        return (self.hip,self.wheel,self.hip)*2

    def apply_xml(self,xml):
        actuators=list(xml.find('actuator'))[:6]
        assert len(actuators)==6
        for i,(a,(limit,*_)) in enumerate(zip(actuators,self.channels())):
            assert a.tag==('velocity' if i in (1,4) else 'position')
            j=xml.find(".//joint[@name='%s']"%a.get('joint'))
            value=f'{-limit:.12g} {limit:.12g}'
            j.set('actuatorfrcrange',value)
            a.set('forcerange',value)
        return xml


DEFAULT=Motors()


def limit(speed,spec):
    maximum,rated,knee,free=spec
    if speed<=0:return maximum
    if speed>=free:return 0.
    if speed<=knee:return maximum-(maximum-rated)*speed/knee if maximum>rated else maximum
    return min(maximum,rated*(free-speed)/(free-knee))


class Envelope:
    """Update the two one-sided bounds from the measured velocity at every substep."""
    def __init__(self,p,motors):
        self.rate=p.d.qvel
        self.ranges=p.m.actuator_forcerange
        self.rows=tuple((i,int(dof),spec) for i,(dof,spec) in enumerate(zip(p.qv,motors.channels())))

    def update(self):
        for i,dof,spec in self.rows:
            v=float(self.rate[dof])
            self.ranges[i,0]=-limit(-v,spec)
            self.ranges[i,1]=limit(v,spec)
