"""Live keyboard control. Maneuvers send targets to the same running MuJoCo plant."""
import numpy as np
from skills import Arena, OUT, POSE, classify, net, start
from adaptive_jump import MODEL, STEP_FILE, impulse, prepare, preload
from recovery_search import recovery
from rmuc2027.field import ROAD_Y, SPAWNS
import motor_limits
from drive import Drive, selected
from step_skill import StepPolicy, selected_step
import step_assist as assist
import double_skill as twin
from jump_input import JumpButton, Footing
from rolling_jump import rolling_ready, rolling_targets, standing_ready, standing_targets
import first_shelf
import road_fast
import ramp_feedback
from jump_terrain import survey
DRIVE_SPEED=1.50
TURN_SPEED=1.35
STEP_SPEED=1.05
ACCEL=1.50

DEFAULT = .22
TAKEOFF = .64
POSE_KEYS = dict(zip('23456', ('front', 'rear', 'inverted', 'left', 'right')))
STEPS = {k: (STEP_FILE[k], h) for k,h in [('0',.06), ('8',.10), ('9',.20)]}
EDGE = 2.16
RADIUS = .068
HIPS = [0, 2, 3, 5]


def recommended_gap(course, height):
    # High stances travel slightly farther during the lowering phase.
    return TAKEOFF + max(0., height-.28)*.20 if course in ('9','J') else .56


def fold_targets(p, folded=False):
    # Start at encoder angles. Avoid repeatedly switching the trained power-on mode
    # while the chassis is resting on the floor. Wheel references are in rad/s.
    prev = p.d.qpos[p.qp].copy()
    if not folded and min(prev[2],prev[5])<-.55:
        # A leg can fold behind the chassis after rolling to a stop.
        # Unwind the hips together before lifting; avoid a large first swing.
        from recovery_search import interpolate
        return interpolate(p,[[-.58,-.10,0.],[-.65,-.92,0.],[-.18,-.59,-2.]],[18,20,10])
    prev[1::3] = 0.
    points = [(16, .38, 1.52, 7.), (16, -.56, 1.26, 8.)]
    if folded:
        points = [(6, -.56, 1.26, 0.)]
    path = []
    for ticks, a, b, rate in points + [(10, -.435, .74, 1.5)]:
        final = np.array([a, 0., b]*2)
        for t in np.arange(1, ticks+1) / ticks:
            u = prev + (final-prev)*t*t*(3.-2.*t)
            u[1::3] = rate*6.*t*(1.-t)
            path.append(u)
        prev = final
    path=np.asarray(path)
    if not folded:
        # The centre pad lets the unpowered chassis lean back. Bring the
        # wheels underneath the CoM before handing off to the balance net.
        q=p.d.qpos[p.qp]
        split=abs(q[0]-q[3])>1.
        offset,wheel=(.24,-5.) if split else (.18,6.)
        path[16:32,HIPS]+=np.linspace(0.,offset,16)[:,None]
        path[32:,HIPS]+=offset
        path[16:32,1::3]*=wheel/8.
        path[32:,1::3]*=wheel/3.
    return path


class Live:
    arena_type = Arena
    def __init__(self, course='1', seed=31, edge=None, friction=1., *, motors=motor_limits.DEFAULT, use_drive=True, step_path=None):
        self.motors=motors
        self.course = course
        self.profile, h = STEPS.get(course, (None, 0.))
        if course == 'J':
            self.profile = 'rmuc_road'
        self.driver = Drive(selected()) if use_drive and motors and course not in POSE_KEYS else None
        self.step_path=step_path
        self.skill=None
        self.braking=None
        self.ledge=None
        self.event='IDLE'
        self.best_top=0
        self.step_body=False
        self.release_requested=False
        self.stair=False
        self.short_deck=False
        self.pair_edge=None
        self.paired=self.quick=False
        if edge is None:edge=assist.RUNUP if self.driver and self.profile else EDGE
        spawn=(5.77,.20,np.pi/2) if self.driver and course=='J' else None
        field=course if course in SPAWNS else None
        if course=='T':
            field,spawn='F',twin.SPAWN

        self.p = type(self).arena_type(h, edge, friction, field=field,motors=motors)
        self.policy = net(MODEL)
        pose = POSE_KEYS.get(course)
        self.p.reset(*POSE.get(pose, (0.,0.)), seed=seed, drop=bool(pose),spawn=spawn)
        self.op = start(self.p, self.policy, False)
        self.configure_drive()
        self.op.length = DEFAULT
        self.reorient = False
        self.saved_length = DEFAULT
        self.op.enabled = not pose
        self.off_ticks = 70 if pose else 0
        self.settle_ticks = 42
        self.phase = 'OFF' if pose else 'DRIVE'
        self.path = None
        self.index = self.retry = self.cooldown = 0
        self.recheck = None
        self.notice, self.notice_ticks = '', 0
        self.peak = self.top_ticks = 0
        self.flat_wait=0
        self.key_gap=None
        self.key_time=self.lift_time=None
        self.last_gap = None
        self.jump_time = None
        self.kind = None
        self.last_u = np.zeros(6)
        self.button=JumpButton()
        self.footing=self.p.footing=Footing(self.p)
        self.shelf_lock=False
        self.shelf_stop=None
        self.fast_flat=False
        self.guard=False
        self.w_release=None
        self.downshift=-10.
        self.tuck_attempted=False
        self.route=None
        self.stop_tick=None
        self.forward_lock=False

    def configure_drive(self):
        if self.motors:
            self.op.velocity_frame=True
            if self.driver:
                self.driver.clear()
            self.op.track_frame=bool(self.profile)
            self.op.drive_speed=2. if self.driver else (STEP_SPEED if self.profile else DRIVE_SPEED)
            self.op.steer_speed=TURN_SPEED
            self.op.spin_speed=1.55
            self.op.accel=ACCEL
            self.op.turn_accel=4.

    @property
    def step_mode(self):
        return bool(self.driver and (self.ledge is not None or (self.profile and self.route is None)))

    @property
    def goal_gap(self):
        if self.pair_edge is not None:return twin.MAX_GAP
        if self.quick:return .34*self.op.drive_speed
        if self.step_mode:
            speed=2.2 if 'SHIFT' in self.op.held else 2.
            return assist.launch_gap(self.op.height,speed)
        if self.motors and self.profile:
            return float(np.interp(self.op.height,[.17,.22,.28,.34],[1.364,1.32,1.30,1.32]))
        return recommended_gap(self.course, self.op.height)

    @property
    def gap(self):
        if self.pair_edge is not None:return twin.gap(self.p,self.pair_edge)
        if self.ledge is not None:return assist.field_gap(self.p,self.ledge)
        if self.driver and (self.p.field or self.p.height>.04):
            return survey(self.p).gap
        if self.course=='J':
            return float(ROAD_Y - max(self.p.d.xpos[self.p.wheels,1]) - RADIUS)
        return float(self.p.edge - max(self.p.d.xpos[self.p.wheels,0]) - RADIUS)

    @property
    def wheel_bottom(self):
        return float(min(self.p.d.xpos[self.p.wheels,2]) - RADIUS)

    def quick_route(self,ledge=None):
        return (abs(self.op.height-.22)<.003 and
                (self.course in STEPS or road_fast.road_approach(self.p,ledge)
                 or (ledge is not None and self.route and self.route.kind=='step' and abs(self.route.slope)<.012)))

    def quick_min(self,ledge=None):
        return (.31 if road_fast.road_approach(self.p,ledge) else .30)*self.op.drive_speed

    def quick_posture(self):
        if road_fast.road_approach(self.p,self.ledge):
            return road_fast.road_ready(self.p,self.op)
        return self.steady_quick() or ramp_feedback.trim(self)>0.

    def coast_frame(self):
        if self.w_release is None:return None
        return round((self.p.d.time-self.w_release)/.02)

    def coast_ready(self):
        # Two control intervals at most. A long deceleration is a different
        # launch pose, even if the speed reference is still positive.
        n=self.coast_frame()
        p,op=self.p,self.op
        delta=RADIUS*p.d.qvel[p.qv[[1,4]]].mean()-op.speed
        return (n is not None and 0<=n<=2 and op.speed>=op.drive_speed-.061
                and op.speed<=op.drive_speed+.005 and abs(op.height-.22)<.002
                and abs(op.length-.22)<.002 and -.014<p.d.xmat[p.base,6]<-.003
                and abs(p.d.qvel[4])<.04 and -.07<delta<.11 and not op.spin
                and abs(op.turn)<.05 and not op.held.intersection(('S','A','D','X','C')))

    def centre_entry(self):
        """One of two verified samples during the 1.5 m/s² ramp."""
        op,p=self.op,self.p
        wheel=RADIUS*p.d.qvel[p.qv[1::3]].mean()
        normal=(abs(op.speed-twin.ENTRY_SPEED)<.015 and
                twin.MIN_GAP<=self.gap<=twin.MAX_GAP and abs(wheel-1.42)<.13)
        late=(abs(op.speed-1.86)<.015 and .53<=self.gap<=.63 and abs(wheel-1.45)<.10
              and abs(p.d.sensor('chassis_gyro').data[0])<.02)
        return ((normal or late) and abs(op.height-.22)<.003 and not op.spin and
                abs(op.turn)<.05 and abs(p.d.xmat[p.base,6]-.046)<.012
                and abs(p.d.qvel[4])<.13 and survey(p).kind=='pair')

    def commit_release(self):
        """W up and 7 can arrive in either order in the same display frame."""
        op,p=self.op,self.p
        n=self.coast_frame()
        if n is None or self.guard or self.footing.run or self.p.tilt()>8.:return False
        if op.spin or abs(op.turn)>.05 or op.held.intersection(('S','A','D','X','C')):return False
        if self.pair_edge is not None:
            if n!=0 or not self.centre_entry():return False
            op.release('W')
            self.start_pair()
            return True
        road=road_fast.road_approach(p,self.ledge)
        if self.quick:
            if not self.quick_min(self.ledge)-1e-8<=self.gap<=.36*op.drive_speed:return False
            if road:
                if n or not road_fast.road_ready(p,op,release=True):return False
            elif not self.coast_ready():return False
        else:
            if not self.goal_gap-assist.LATE<=self.gap<=self.goal_gap+.01:return False
            if n>0:
                if (self.course!='9' or n>4 or abs(op.height-.22)>.002 or
                    abs(op.speed-(op.drive_speed-.03*n))>.002 or
                    abs(RADIUS*p.d.qvel[p.qv[1::3]].mean()-op.drive_speed)>.08 or
                    abs(p.d.qvel[4])>.08 or abs(p.d.xmat[p.base,6])>.025):return False
            elif not self.steady_quick() and not (road and road_fast.road_ready(p,op,release=True)):
                return False
            # Hold the pre-release reference through crouch, then brake on landing.
            op.speed=op.drive_speed
            op.held.add('W')
        self.start_step()
        self.release_requested=True
        return True

    @property
    def ready(self):
        if self.driver and self.p.field:
            terrain=survey(self.p)
            if terrain.kind=='pair':
                return (self.phase=='DRIVE' and not self.cooldown and 'W' in self.op.held
                        and .53<=terrain.gap<=1.08 and self.op.speed<=1.875)
        if self.step_mode:
            return (self.phase=='DRIVE' and not self.cooldown and 'W' in self.op.held
                    and not self.op.spin and abs(self.op.turn)<.05
                    and (-assist.LATE<=self.gap-self.goal_gap<=assist.PROMPT or
                         (self.quick_route(self.ledge)
                          and self.quick_min(self.ledge)-1e-8<=self.gap<self.goal_gap)))
        if self.motors and self.profile:
            return (self.phase=='DRIVE' and not self.cooldown and self.op.speed>=.49
                    and 'W' in self.op.held and abs(self.op.turn)<.05
                    and -.025<=self.gap-self.goal_gap<=.36)
        return self.phase == 'DRIVE' and not self.cooldown and self.op.speed >= .49 and abs(self.gap-self.goal_gap) <= .012

    def message(self, msg):
        self.notice, self.notice_ticks = msg, 45

    def begin(self, phase, path):
        if phase=='PRELOAD' or (phase=='JUMP' and self.phase!='PRELOAD'):
            # A tilted takeoff may add yaw even when no turn was commanded.
            self.takeoff_heading=self.op.heading
            self.footing.reset()
            self.button.launch()
            self.lift_time=None
        self.phase, self.path, self.index = phase, path, 0
        if self.driver and phase not in ('DRIVE','ARMED'):
            self.flat_wait=0
            self.driver.clear()

    def handoff(self, phase, height, speed=0.):
        old = self.op
        self.op = start(self.p, self.policy, False)
        self.configure_drive()
        self.op.length, self.op.height = old.length, height
        self.op.held = old.held.copy()
        self.op.speed = speed
        if self.driver:
            self.driver.clear(speed,height)
        self.begin(phase, None)

    def enable(self):
        self.kind = classify(self.p.d.xmat[self.p.base])
        if self.reorient and self.kind == 'inverted':
            self.begin('OFF', None)
            self.message('Still inverted   |   R to retry')
            return
        self.reorient = False
        self.op.enabled = True
        if self.kind == 'normal':
            self.begin('RISE', fold_targets(self.p))
        else:
            from tipped_recovery import path_for
            path=path_for(self.p,self.kind)
            if path is not None:
                self.kind='tipped'
                self.message('Simulation trial   |   front projection may carry load')
            elif self.kind=='rear':
                from rear_recovery import rear_path
                path=rear_path(self.p)
            else:path=recovery(self.p,self.kind)
            self.begin('RIGHTING',path)
            self.recheck = len(self.path) + 64

    def power(self):
        self.button.reset()
        self.footing.reset()
        self.guard=self.shelf_lock=self.fast_flat=False
        self.w_release=None
        self.downshift=-10.
        self.tuck_attempted=False
        self.route=None
        self.stop_tick=None
        self.forward_lock=False
        self.shelf_stop=None
        self.flat_wait=0
        if self.phase in ('PRELOAD','JUMP'):
            self.op.length = self.saved_length
        self.op.stop()
        self.skill=None
        self.braking=None
        self.ledge=None
        self.pair_edge=None
        self.quick=self.paired=False
        self.event='OFF'
        self.release_requested=False
        self.reorient = False
        self.notice_ticks = self.cooldown = self.retry = 0
        self.recheck = None
        self.jump_time = None
        self.p.monitor=None
        self.settle_ticks = 42
        if self.phase != 'OFF':
            self.op.enabled = False
            self.off_ticks = 0
            self.begin('OFF', None)
        elif self.off_ticks < self.settle_ticks:
            # A fast R double-tap can catch the linkage in free fall.
            self.begin('SETTLING', None)
        else:
            self.enable()

    def refuse(self,event,reason):
        self.event=event
        self.button.repeat=False
        self.flat_wait=0
        if self.phase=='ARMED':self.begin('DRIVE',None)
        self.message('7 blocked   |   '+reason)
        self.stop_approach('7 blocked   |   '+reason)

    def stop_approach(self,reason):
        if not self.driver or self.guard or self.phase!='DRIVE' or self.stop_tick is not None:return
        if self.op.speed<.08:
            self.forward_lock='W' in self.op.held
            self.op.stop()
            return
        self.forward_lock='W' in self.op.held
        self.op.stop()
        self.braking=None
        self.w_release=None
        self.stop_tick=0
        wheel=RADIUS*self.p.d.qvel[self.p.qv[1::3]].mean()
        self.stop_gain=float(np.clip((wheel-.1)/1.3,0.,1.))*(1.-2.5*max(
            0.,max(self.op.height,self.op.length)-.24)) if (abs(self.op.turn)<.15
            and self.p.tilt()<6. and self.driver.active and not self.footing.run) else 0.
        if self.event=='LANDING' and self.cooldown>24:
            # Wheel speed can overshoot during the first 240 ms of load
            # transfer. The full stationary-road correction tips the tail down.
            self.stop_gain*=.6
        if self.event=='WALL' and self.route is not None and self.route.gap<.80:
            self.stop_gain=0.
        self.message(reason+'   |   braking, release W')

    def flat_ready(self):
        op,p=self.op,self.p
        speed=RADIUS*p.d.qvel[p.qv[[1,4]]].mean()
        return abs(speed-op.speed)<.145 and abs(p.d.xmat[p.base,6])<.028 and abs(p.d.qvel[4])<.25

    def short_flat(self,targets):
        self.skill=self.p.monitor=self.braking=None
        self.paired=self.stair=self.short_deck=False
        self.fast_flat=True
        self.jump_speed=self.op.speed
        self.initial=self.op.height
        self.saved_length=self.op.length
        self.heights=[]
        self.targets=targets
        self.jump_time=self.p.d.time
        self.last_gap=self.gap
        self.launch_z=self.wheel_bottom
        self.peak=self.top_ticks=self.best_top=self.notice_ticks=0
        self.step_body=False
        self.recheck=None
        self.event='JUMP'
        self.begin('JUMP',targets)

    def steady_quick(self):
        p,op=self.p,self.op
        wheel=RADIUS*p.d.qvel[p.qv[[1,4]]].mean()
        return (-.014<p.d.xmat[p.base,6]<-.003 and abs(p.d.qvel[4])<.04
                and abs(wheel-op.speed)<.07 and abs(op.height-.22)<.002
                and abs(op.length-.22)<.002 and abs(op.speed-op.drive_speed)<.01)

    def flat_launch(self,queued):
        op,p=self.op,self.p
        if op.held.intersection(('S','A','D','Q','E')) or abs(op.turn)>.05 or op.spin or op.speed<-.04:
            self.event='REJECTED'
            self.flat_wait=0
            self.message('7 needs straight motion')
            return True
        moving='W' in op.held
        if rolling_ready(p,op):
            self.short_flat(rolling_targets(p,op))
            return True
        if standing_ready(p,op):
            self.short_flat(standing_targets(p,op))
            return True
        if (moving and self.steady_quick()) or (not moving and self.coast_ready()):
            self.quick=True
            self.start_step()
            self.stair=False
            self.p.monitor=None
            return True
        steady=(abs(op.speed-op.drive_speed)<.01 if moving else abs(op.speed)<.005)
        # Do not start on the first solver frame while the robot is
        # still falling onto the field. Let initial height tracking finish.
        settling=moving and p.d.time-self.downshift<1.1
        if not settling and steady and self.flat_ready() and abs(op.height-op.length)<.002 and self.footing.loaded>=4:
            return False  # use the existing height-dependent crouch
        if not queued:
            self.flat_wait=120
            self.event='WAIT'
            self.message('7 queued   |   waiting for stable launch')
        return True

    def jump(self,queued=False,repeat=False):
        if self.phase != 'DRIVE' or self.cooldown or self.p.tilt() > 8.:
            self.message('Wait for balance')
            return
        op = self.op
        if self.guard or self.footing.run:
            self.message('7 blocked by body contact')
            return
        if not queued:
            self.key_time=self.p.d.time
            self.lift_time=None
            self.key_gap=self.gap
            self.jump_time=None
            self.fast_flat=False
            self.shelf_stop=None
            self.braking=None
        if self.driver and not queued:
            self.quick=False
            self.pair_edge=None
            self.ledge=None
            self.route=survey(self.p)
            self.key_gap=self.route.gap if np.isfinite(self.route.gap) else None
            if not repeat and ('W' in op.held or op.speed>.04):
                r=self.route
                if r.jumpable:
                    self.ledge=r.edge
                    if r.kind=='pair':self.pair_edge=r.edge
                elif r.kind!='open' and r.gap<max(1.15,op.speed*1.20):
                    self.refuse('WALL' if r.kind!='drop' else 'DROP',r.kind+' ahead')
                    return
            if (self.quick_route(self.ledge) and
                    self.gap<self.goal_gap-assist.LATE):
                self.quick=True
        if not repeat and self.step_mode and ('W' in op.held or abs(op.speed)>.04):
            if 'W' not in op.held and not queued and self.commit_release():return
            if 'W' not in op.held or op.spin or abs(op.turn)>.05 or op.held.intersection(('A','D','S')):
                self.refuse('REJECTED','approach straight')
                return
            late=.53 if self.pair_edge is not None else (self.quick_min(self.ledge) if self.quick else self.goal_gap-assist.LATE)
            if self.gap+1e-8<late:
                self.refuse('TOO_LATE','too close')
                return
            if self.pair_edge is not None and (op.speed>=1.876 or abs(op.length-.22)>.003):
                self.refuse('UNSTABLE','outside two-step launch range')
                return
            if not queued:
                self.key_gap=self.gap
                self.key_time=self.p.d.time
                self.lift_time=None
                self.event='ARMED'
                self.notice_ticks=0
                self.begin('ARMED',None)
                return
            if self.pair_edge is not None:self.start_pair()
            else:self.start_step()
            return
        if self.driver and self.flat_launch(queued):return
        moving = op.speed >= .42
        if (abs(op.speed) > .04 and not moving) or abs(op.turn) > .05 or op.spin:
            self.message('Stop or drive straight at full speed')
            return
        if not queued:self.key_gap=self.gap
        if self.motors and moving:
            if not self.driver and self.profile and self.ready and self.gap>self.goal_gap:
                self.notice_ticks=0
                self.begin('ARMED',None)
                return
            if op.speed<op.drive_speed-.055 or 'W' not in op.held:
                self.message('Hold W until full speed')
                return
            self.jump_profile = 'drive_moving' if self.driver else 'drive_'+('road' if self.course in ('9','J') else 'small' if self.profile else 'moving')
        elif moving:
            self.jump_profile = self.profile or 'moving'
        else:
            # The upward stroke starts with a different pitch rate after a deep squat.
            self.jump_profile = 'flatb' if op.height <= DEFAULT+.001 else 'flat'
        self.skill=None
        self.paired=False
        self.p.monitor=None
        self.stair = bool(not self.driver and moving and self.profile and not repeat)
        self.event='PRELOAD'
        self.step_body=False
        self.jump_speed = op.speed
        self.saved_length = op.length
        self.initial = op.height
        self.heights = preload(self.initial, self.stair, self.stair and (self.motors is not None or self.course in ('9','J')))
        if self.motors and not moving and self.initial>=.30:
            # Let a long stationary descent settle before the upward stroke.
            self.heights=np.insert(self.heights,len(self.heights)-8,[.17]*4)
        self.targets = impulse(self.jump_profile)
        if self.driver and moving:
            # Transfer the 05 flat impulse from its 1.5 m/s reference.
            # Simulation-only pitch trim for the first 120 ms of extension.
            self.targets = self.targets.copy()
            self.targets[:,1::3] += (self.jump_speed-1.5)/RADIUS
            trim = .059 - .22*(self.initial-.22)
            self.targets[:6,HIPS] += trim
        op.held.difference_update(('X','C'))
        self.recheck = None
        self.begin('PRELOAD', None)
        self.jump_time = self.p.d.time
        self.last_gap = self.gap
        self.launch_z = self.wheel_bottom
        self.peak = self.top_ticks = self.notice_ticks = 0

    def start_pair(self):
        self.paired=self.stair=True
        self.quick=self.short_deck=self.release_requested=False
        self.braking=None
        self.heights=[]
        self.initial=self.op.height
        self.saved_length=self.op.length
        self.jump_speed=self.op.speed
        self.last_gap=self.gap
        self.jump_time=self.p.d.time
        self.launch_z=self.wheel_bottom
        self.peak=self.top_ticks=self.best_top=self.notice_ticks=0
        self.step_body=False
        self.recheck=None
        self.skill=twin.Rebound(self.jump_speed,self.step_path)
        import json
        from drive import ROOT
        params=json.loads((ROOT/'rl/double.json').read_text())
        self.landing=params['landing']
        self.pitch_fit=params['pitch_fit']
        self.targets=self.skill.targets.copy()
        if abs(self.jump_speed-1.86)<.015:
            self.targets[:9,1::3]+=(self.jump_speed-twin.ENTRY_SPEED)/RADIUS
        n,at,_=self.pair_edge
        self.ledge=(n,at+.80,self.pair_edge[2]+.10)
        self.p.monitor=assist.Landing(self.p,self.ledge,paired=True)
        self.event='JUMP'
        self.op.held.difference_update(('X','C'))
        self.begin('JUMP',self.targets)

    def start_step(self):
        self.paired=False
        op=self.op
        self.initial=op.height
        self.jump_speed=op.speed
        self.stair=True
        self.release_requested=False
        self.saved_length=op.length
        self.heights=preload(self.initial,False,False)
        self.targets=impulse('drive_moving').copy()
        self.targets[:,1::3]+=(self.jump_speed-1.5)/RADIUS
        self.targets[:6,HIPS]+=.059-.22*(self.initial-.22)
        if self.quick:
            from fit_quick import quick_prior
            import json
            from drive import ROOT
            params=json.loads((ROOT/'rl/step.json').read_text())['quick22']
            self.targets=quick_prior(self.jump_speed,self.initial,params)
            if self.ledge is not None:self.targets[:5,1::3]+=ramp_feedback.trim(self)
            self.heights=[]
        self.short_deck=(road_fast.road_approach(self.p,self.ledge) or
                         (not self.p.field and self.ledge is not None and
                          2.*(abs(self.ledge[0])@self.p.m.geom_size[self.p.step_id,:2])<2.3))
        self.p.monitor=assist.Landing(self.p,self.ledge)
        self.braking=None
        self.skill=StepPolicy(self.step_path or selected_step(),self.jump_speed,self.initial)
        self.last_gap=self.gap
        self.jump_time=self.p.d.time
        self.launch_z=self.wheel_bottom
        self.peak=self.top_ticks=self.best_top=self.notice_ticks=0
        self.step_body=False
        self.event='PRELOAD'
        self.recheck=None
        op.held.difference_update(('X','C'))
        self.begin('PRELOAD',None)

    def choose_second(self):
        # k=22, 440 ms since motion start. The second controller has no
        # permission to act until the first shelf has taken both wheel loads.
        p,foot=self.p,self.footing
        loaded=(p.monitor.lower_ticks>=8 and foot.touch is not None and
                foot.loaded>=1 and not foot.impact and not p.monitor.face and p.tilt()<10.)
        if self.button.allows_second(p.d.time) and loaded:
            self.button.launch()
            return
        self.button.repeat=False
        self.shelf_lock='W' in self.op.held
        self.op.stop()
        self.saved_length=self.op.length=DEFAULT
        self.path,h,v=first_shelf.start(p)
        self.shelf_stop=h,v
        self.index=0
        self.ledge=self.pair_edge
        self.pair_edge=None
        self.skill=None
        self.paired=False
        p.monitor=assist.Landing(p,self.ledge)
        self.message('Hop 1   |   brake on shelf' if loaded else 'No safe support   |   second blocked')

    def repeat_if_ready(self):
        p,foot=self.p,self.footing
        if self.phase!='DRIVE' or self.jump_time is None or not self.button.allows_second(p.d.time):
            return
        if foot.impact or p.tilt()>12 or p.d.time-self.jump_time>3.:
            self.button.repeat=False
            self.message('Second cancelled   |   check landing')
            return
        # On a cross-slope a single substep of unload used to reset the
        # whole second-hop wait. Require load now and >= 80% over 60 ms.
        supported=foot.loaded>=16 or (foot.loaded>=2 and len(foot.recent)==48 and sum(foot.recent)>=39)
        if (self.cooldown or foot.touch is None or not supported or p.tilt()>4.
                or self.flat_wait or not self.flat_ready()):return
        if self.stair and (self.p.monitor is None or not self.p.monitor.ok or self.p.monitor.face):return
        moving='W' in self.op.held
        if moving and not self.steady_quick():return
        if not moving and abs(self.op.speed)>.005:return
        if moving:
            ahead=survey(p)
            # A manually held 7 is the only authority for hop two. Require
            # sufficient run-out for the complete airborne and landing interval.
            if ahead.gap<max(1.6,1.05*self.op.drive_speed):
                self.route=ahead
                self.refuse('REJECTED','no space for second')
                return
        self.jump(repeat=True)

    def cancel_prep(self):
        self.button.repeat=False
        self.skill=None
        self.event='CANCELLED'
        self.p.monitor=None
        if self.driver:
            self.driver.clear(self.op.speed,self.op.height)
        self.op.length = self.saved_length
        self.jump_time = None
        self.begin('DRIVE', None)
        self.message('Jump cancelled')

    def key(self, key, down=True):
        if (key=='W' and not down and self.driver and 'W' in self.op.held and
                self.phase=='DRIVE' and self.jump_time is not None and
                self.p.d.time-self.jump_time<2.8 and self.op.speed>.5 and
                self.footing.touch is not None and not self.footing.run):
            ahead=survey(self.p)
            if ahead.gap<1.9 and ahead.kind in ('blocked','wall','drop'):
                self.stop_approach('Limited landing space')
        if key=='W' and self.forward_lock:
            if not down:self.forward_lock=False
            return
        if self.stop_tick is not None and key in ('W','7','S','A','D','Q','E','X','C','SHIFT') and down:
            if key=='W':self.forward_lock=True
            self.message('Braking   |   release W and wait for balance')
            return
        if key=='7' and down and self.forward_lock:
            self.message('Release W before another jump')
            return
        if key=='7':
            if not down:
                self.button.release()
            elif self.button.down:
                return
            elif not self.flat_wait and self.phase=='DRIVE' and not self.cooldown:
                self.button.press(self.p.d.time)
                self.jump()
            elif self.phase=='DRIVE' and self.cooldown:
                self.message('7   |   wait for landing recovery')
                if self.driver and 'W' in self.op.held and survey(self.p).gap<1.90:
                    self.stop_approach('7 waiting for balance')
            return
        if self.guard and down and key not in ('R',' '):
            self.message('Body load fault   |   R to disable')
            return
        if key=='W' and down and self.flat_wait and self.key_time==self.p.d.time:
            self.flat_wait=0
            self.op.press('W')
            self.jump()
            return
        if (key=='W' and down and self.phase in ('JUMP','PRELOAD') and self.index==0
                and self.jump_time==self.p.d.time and not self.stair and self.jump_speed==0.):
            # GLFW can deliver 7 before W during the very same control tick.
            self.phase='DRIVE'
            self.path=self.jump_time=None
            self.button.count=0
            self.fast_flat=False
            self.op.press('W')
            self.jump()
            return
        if key=='W' and self.shelf_lock:
            if not down:self.shelf_lock=False
            return
        if down and key in (' ','R','S','A','D','Q','E'):
            self.button.repeat=False
            if key==' ':self.button.reset()
        if self.flat_wait and ((key=='W' and not down) or key in ('SHIFT','A','D','Q','E','S','R',' ')):
            self.flat_wait=0
            self.button.repeat=False
            self.event='CANCELLED'
            self.message('7 cancelled   |   approach interrupted')
        if key=='SHIFT' and not down and self.op.speed>2.01:
            self.downshift=self.p.d.time
        if key=='W':
            if down:self.w_release=None
            elif 'W' in self.op.held:self.w_release=self.p.d.time
        if down and key in (' ','A','D','S','Q','E'):self.w_release=None
        if self.phase=='ARMED':
            if not down and key=='W' and self.commit_release():return
            if (not down and key=='W') or (down and key in (' ','S','A','D','R','Q','E')):
                self.begin('DRIVE',None)
                self.key_gap=None
                self.pair_edge=None
                self.ledge=None
                self.quick=False
                self.button.repeat=False
                self.event='CANCELLED'
                self.message('7 cancelled   |   approach interrupted')
                if key!='R' and self.op.speed>=.08 and survey(self.p).gap<1.90:
                    self.stop_approach('7 cancelled')
                    if key=='W' and not down:self.forward_lock=False
                    if key not in ('R',' '):return
        if self.skill and self.phase=='PRELOAD' and key=='W':
            self.release_requested=not down
            return
        if not down:
            self.op.release(key)
            if self.driver and key in ('Q','E') and self.op.spin == (1 if key=='Q' else -1):
                self.op.spin=0
            if key == 'W' and self.phase == 'PRELOAD' and self.jump_speed >= .42:
                self.cancel_prep()
        elif key == 'SHIFT' and self.phase in ('DRIVE','ARMED','PRELOAD','JUMP'):
            self.op.held.add(key)
        elif key == 'R':
            self.power()
        elif key == ' ':
            self.op.stop()
            if self.phase == 'PRELOAD':
                self.cancel_prep()
        elif self.phase == 'DRIVE' and key in ('X','C'):
            if key not in self.op.held:
                self.op.press(key)
                self.op.held.add(key)
        elif self.phase == 'DRIVE' and key == 'Z':
            self.op.held.difference_update(('X','C'))
            self.op.length = DEFAULT
        elif self.phase in ('DRIVE','JUMP') and (self.phase == 'DRIVE' or key in 'WASD'):
            self.op.press(key)

    def command(self):
        p = self.p
        if self.flat_wait:
            self.flat_wait-=1
            self.jump(queued=True)
            if not self.flat_wait and self.phase=='DRIVE' and self.event=='WAIT':
                self.event='CANCELLED'
                self.message('Jump cancelled   |   motion not steady')
        self.repeat_if_ready()
        if self.phase=='ARMED' and self.step_mode:
            # Only the operator can arm. Keep the exact same rolling DRIVE history.
            self.index+=1
            if self.index>175 or 'W' not in self.op.held or self.p.tilt()>8.:
                self.begin('DRIVE',None)
                self.refuse('CANCELLED','timeout or tilt')
            elif self.pair_edge is not None:
                # Accelerator ramp is still active here. Match the launch state, not cruise speed.
                if self.centre_entry():
                    self.begin('DRIVE',None)
                    self.jump(queued=True)
                elif self.gap<.53 or self.op.speed>=1.845 or survey(p).kind!='pair':
                    self.begin('DRIVE',None)
                    self.refuse('UNSTABLE','outside two-step window')
            elif self.gap<=self.goal_gap:
                speed=RADIUS*p.d.qvel[p.qv[[1,4]]].mean()
                if not self.quick and ramp_feedback.defer(self):
                    self.quick=True
                    return self.drive_tick()
                if self.quick and not self.quick_posture():
                    self.begin('DRIVE',None)
                    self.refuse('UNSTABLE','unstable quick launch')
                elif (not self.quick and self.p.d.time-self.downshift<1.1
                      and not self.steady_quick() and self.quick_route(self.ledge)):
                    # A still-decelerating chassis can pitch onto its rear during
                    # the long preload. Retain the key and target the quick window.
                    self.quick=True
                    return self.drive_tick()
                elif self.op.speed>=1.9 and abs(speed-self.op.speed)<.20 and abs(self.op.turn)<.05:
                    self.begin('DRIVE',None)
                    self.jump(queued=True)
                elif self.gap<self.goal_gap-assist.LATE:
                    self.begin('DRIVE',None)
                    self.refuse('UNSTABLE','not enough run-up')
            if self.phase=='ARMED':
                return self.drive_tick()
        if self.phase=='ARMED':
            # Only a user-issued 7 may enter this short buffer. No velocity change.
            if self.gap<=self.goal_gap:
                self.begin('DRIVE',None)
                self.jump(queued=True)
            else:
                self.index+=1
                if self.index>=30:
                    self.begin('DRIVE',None)
                    self.message('Jump cancelled')
                return self.op.tick()
        if self.recheck is not None:
            if self.recheck == 0:
                self.recheck = None
                if p.d.xmat[p.base,8] < .98:
                    self.op.stop()
                    self.op.enabled = False
                    self.off_ticks = 0
                    if self.retry or self.kind not in ('left', 'right'):
                        self.begin('OFF', None)
                        self.message('Recovery failed   |   R to retry')
                    else:
                        self.retry = 1
                        self.settle_ticks = 50
                        self.begin('SETTLING', None)
            else:
                self.recheck -= 1
        if self.phase in ('OFF', 'SETTLING'):
            if self.phase == 'SETTLING' and self.off_ticks >= self.settle_ticks:
                self.enable()
            else:
                self.off_ticks += 1
                return np.zeros(6), False
        if self.phase == 'PRELOAD':
            if self.index < len(self.heights):
                i = self.index
                self.index += 1
                if self.skill:
                    return prepare(self.op,self.initial,self.heights,i,True,False)
                initial=min(self.initial,.22) if self.motors and self.stair and self.course=='J' else self.initial
                return prepare(self.op, initial, self.heights, i, self.jump_speed >= .42, self.stair)
            self.op.length = self.saved_length
            self.event='JUMP'
            if self.skill and self.release_requested:self.op.release('W')
            self.begin('JUMP', self.targets)
        if self.path is not None:
            if self.paired and self.index==first_shelf.SPLIT:
                self.choose_second()
            if self.index < len(self.path):
                self.index += 1
                u=self.path[self.index-1]
                if self.phase=='JUMP' and self.skill:
                    k=self.index-1
                    u=self.skill.command(p,k,u)
                    if self.paired and k==5:
                        # Last part of the first loaded stroke. A low pitch
                        # rate here predicts landing with the nose raised.
                        pitch_rate=p.d.sensor('chassis_gyro').data[1]
                        trim=np.clip(29.*(pitch_rate-1.410),-1.20,0.)
                        if trim:
                            u=u.copy()
                            u[1::3]+=trim
                    if self.paired and k==29:
                        # Last loaded frame of takeoff. Predict pitch drift from the IMU and encoders.
                        q=p.d.qpos[p.qp].reshape(2,3).mean(0)
                        pred=np.dot(self.pitch_fit,[-p.d.xmat[p.base,6],p.d.sensor('chassis_gyro').data[1],q[0],q[2],1.])
                        u[HIPS]+=np.clip(.33*(pred+.038),-.04,.09)
                    if self.paired and k>=44:
                        j=3*((k-44)//2)
                        c,e,w=self.landing[j:j+3]
                        u+=np.array([c+e,w,c-e]*2)
                    if self.short_deck and k==14 and 'W' not in self.op.held:
                        self.braking=(road_fast.landing_brake(p,self.jump_speed) if self.quick
                                      else assist.road_brake(self.jump_speed))
                    if self.braking:
                        c1,c2,e2,w2,_,_,_,e1,w1=self.braking
                        c,e,w=(c1,e1,w1) if k<20 else (c2,e2,w2)
                        u+=np.array([c+e,w,c-e]*2)
                return u, True
            if self.phase == 'JUMP':
                self.event='LANDING'
                if self.shelf_stop is not None:
                    self.handoff('DRIVE',*self.shelf_stop)
                elif self.fast_flat:
                    self.handoff('DRIVE',.24,self.jump_speed)
                elif self.paired:
                    self.handoff('DRIVE',self.landing[10],self.landing[9])
                elif self.braking:
                    self.brake_ticks=54
                    self.handoff('DRIVE',self.braking[5],self.braking[4])
                else:
                    self.handoff('DRIVE', .32 if self.stair and not self.skill else .25, self.jump_speed)
                self.cooldown = 36
                self.recheck = None
            elif self.phase == 'RISE':
                if p.tilt()>20.:
                    self.power()
                    self.message('Unsafe rise   |   R to retry')
                    return np.zeros(6),False
                if self.tuck_attempted:
                    self.guard=False
                    self.footing.reset()
                self.handoff('DRIVE', .17)
                self.cooldown = 55
            elif self.kind == 'inverted':
                # Roll to one end, settle passively and select the next stage from the IMU.
                self.op.enabled = False
                self.off_ticks, self.settle_ticks = 0, 60
                self.reorient = True
                self.recheck = None
                self.begin('SETTLING', None)
                return np.zeros(6),False
            elif p.tilt() > 36.:
                self.power()
                self.message('Recovery stopped   |   R to retry')
                return np.zeros(6),False
            else:
                self.handoff('DRIVE', .20)
                self.cooldown = 64
        if self.phase == 'DRIVE':
            return self.drive_tick()
        return self.op.tick()

    def try_tail_support(self):
        if (not self.guard or self.tuck_attempted or self.phase!='DRIVE' or
                self.footing.run<20 or self.footing.current!='tail' or not self.op.enabled):return
        from tail_support import path_for
        path=path_for(self.p)
        if path is None:return
        self.tuck_attempted=True
        self.op.stop()
        self.op.length=DEFAULT
        self.recheck=self.skill=self.braking=self.shelf_stop=None
        self.p.monitor=self.jump_time=None
        self.button.reset()
        self.stair=self.paired=self.fast_flat=self.short_deck=False
        self.pair_edge=self.ledge=None
        self.event='CONTACT'
        self.begin('RISE',path)
        self.message('Tail contact   |   one controlled tuck')

    def drive_tick(self):
        p = self.p
        op = self.op
        direction = int('X' in op.held) - int('C' in op.held)
        if self.phase=='DRIVE' and direction and abs(op.length-op.height) < .00151:
            op.length = float(np.clip(op.length + .0015*direction, .17, .34))
        if self.driver:
            driver = self.driver
            # Simulation keys specify the reference at the output of the
            # motion manager. Real parsing and eligibility remain in 04.
            op.drive_speed = 2.2 if 'SHIFT' in op.held else 2.
            speed = op.drive_speed*(int('W' in op.held)-int('S' in op.held))
            rate = 2.*(int('A' in op.held)-int('D' in op.held))
            if op.spin:
                speed,rate = 0.,8.*op.spin
            length=op.length
            # W may have been released in flight, before DRIVE took over.
            # Keep the commanded stop when the runway ahead is short.
            if (p.field and not self.stair and self.event=='LANDING' and not speed
                    and not rate and self.stop_tick is None and driver.active
                    and op.speed>1. and p.tilt()<5. and self.footing.touch is not None
                    and self.jump_time is not None and p.d.time-self.jump_time<2.8):
                ahead=survey(p)
                if ahead.gap<1.9 and ahead.kind in ('blocked','wall','drop'):
                    self.stop_approach('Limited landing space')
            # Braking is requested by releasing W. Never reduce the approach speed.
            if self.stop_tick is None and (((self.stair and self.skill and not self.short_deck) or
                 (not self.stair and p.field and self.jump_time is not None))
                    and driver.active and speed==0.
                    and self.jump_time is not None and p.d.time-self.jump_time<2.8):
                extra=.019 if self.stair else .040
                driver.speed=max(0.,driver.speed-extra)
            if self.braking:
                if speed or self.brake_ticks<=0:
                    self.braking=None
                else:
                    length=.22
                    if driver.active:driver.speed=max(0.,driver.speed-self.braking[6])
                    self.brake_ticks-=1
            i=self.stop_tick
            if i is not None:
                speed=rate=0.
                if driver.active:driver.speed=max(0.,driver.speed-.05*self.stop_gain)
            resume_heading=(not driver.active and self.phase=='DRIVE' and self.event=='LANDING'
                            and not self.stair and self.jump_time is not None and p.field and not rate)
            u = driver.step(p,(speed,rate,length),self.last_u if driver.active else None)
            if resume_heading:
                from drive import wrap
                error=wrap(self.takeoff_heading-driver.heading)
                driver.heading=wrap(driver.heading+np.clip(error,-.23,.23))
            if i is not None:
                # Blend a finite braking correction into the same drive targets.
                # The next actor frame receives the actual targets sent to the plant.
                if self.footing.run or self.guard:self.stop_gain=0.
                u=u+np.array([-.10,9.,-.10]*2)*self.stop_gain*np.clip((22-i)/4,0.,1.)
                if i>=32 and driver.speed==0.:
                    driver.ref=p.d.qpos[p.qp[1::3]].mean()
                    self.stop_tick=None
                else:self.stop_tick=i+1
            op.speed,op.turn,op.height = driver.speed,driver.turn,driver.height
            op.heading=op.target_heading=driver.heading
            op.ref=driver.ref
            return u,True
        return self.op.tick()

    def tick(self):
        self.cooldown = max(0, self.cooldown-1)
        self.notice_ticks = max(0, self.notice_ticks-1)
        self.last_u, on = self.command()
        self.footing.frame_run=0
        self.p.advance(self.last_u, on)
        if self.stop_tick is not None and self.footing.frame_run and self.phase=='DRIVE':
            # Contact already happened. Count it as a failure and stop pushing
            # against the face even when the impulse was shorter than a frame.
            self.stop_tick=None
            self.op.stop()
            self.handoff('DRIVE',DEFAULT,0.)
            self.message('Contact during braking   |   release W, check clearance')
        if self.jump_time is not None:
            if self.lift_time is None and self.wheel_bottom-self.launch_z>.005:
                self.lift_time=self.p.d.time
            if self.p.d.time - self.jump_time < len(self.heights)*.02 + (1.10 if self.paired else .75):
                self.peak = max(self.peak, self.wheel_bottom-self.launch_z)
            on_top=assist.supported(self.p,self.ledge) if self.ledge is not None else self.p.on_top()
            touch=self.p.other_contact()
            supported=on_top and not touch and self.p.tilt()<8.
            self.top_ticks=self.top_ticks+1 if supported else 0
            self.best_top=max(self.best_top,self.top_ticks)
            self.step_body|=self.footing.impact
            if self.p.monitor is not None and self.event in ('PRELOAD','JUMP','LANDING','TOP'):
                self.step_body|=self.p.monitor.body
                if self.event=='TOP' and self.step_body:self.event='CONTACT'
                if self.event=='LANDING':
                    if self.p.monitor.ok:self.event='CONTACT' if self.step_body or self.p.monitor.face else 'TOP'
                    elif self.p.d.time-self.jump_time>2.65:self.event='MISSED'
        if self.phase in ('DRIVE','ARMED') and self.driver and self.footing.frame_run>=20 and not self.guard:
            if self.phase=='ARMED':
                self.begin('DRIVE',None)
                self.event='CONTACT'
            self.guard=True
            self.button.repeat=False
            self.flat_wait=0
            self.op.stop()
            self.message('Sustained body load   |   stop and inspect   |   R to disable')
        if self.guard:self.try_tail_support()
        return self.last_u, on


def LegacyLive(*args,**kwargs):
    """For reproducibility of the archived constant-limit, 0.52 m/s experiments."""
    return Live(*args,motors=None,**kwargs)
