"""V9 native simulation recorder. No contact signal is returned to a controller.

Each JSON file is an independent list of Trace7-compatible frames. v9.contacts
groups non-wheel forces by exact (robot geom, environment geom) within one tick.
normal_n[j] sums the positive normal forces of that pair at substep j. Peak is
the largest individual point force, not the sum. Count time once per loaded
substep even if several geoms or several points were loaded simultaneously.
"""
from collections import deque
from datetime import datetime
import json
from uuid import uuid4

import mujoco as mj
import numpy as np

from explore7 import Trace7
from body_proxy import BASE_NAME, PAYLOAD_NAME


class Contacts:
    """Measure after mj_step, in parallel with the stock Footing observer."""

    def __init__(self,s):
        self.dt=float(s.p.m.opt.timestep)
        self.surfaces=s.footing.surfaces
        self.wheels=s.footing.wheels
        self.force=np.empty(6)
        self.names=[s.p.m.geom(i).name or 'geom_%d'%i for i in range(s.p.m.ngeom)]
        self.alias={BASE_NAME:'base_box',PAYLOAD_NAME:'payload'}
        self.episode=0
        self.last=-1.
        self.part=self.surface=''
        self.peak_n=self.impulse_ns=self.duration_ms=0.
        self.begin()

    def begin(self):
        self.steps=self.loaded=self.both=0
        self.active=self.onset=False
        self.pairs={}
        self.motor_peak=0.
        self.wheel_faces=0

    def observe(self,p):
        self.steps+=1
        self.motor_peak=max(self.motor_peak,float(np.max(np.abs(p.d.actuator_force[:6]))))
        total=0.
        both=0
        for j,c in enumerate(p.d.contact):
            if c.dist>0.:continue
            a,b=c.geom
            if b in self.surfaces:a,b=b,a
            if a not in self.surfaces or b in self.surfaces:continue
            mj.mj_contactForce(p.m,p.d,j,self.force)
            f=float(self.force[0])
            if f<=0.:continue
            if b in self.wheels:
                if f>1.:
                    if abs(c.frame[2])>.8:both|=self.wheels[b]
                    else:self.wheel_faces|=self.wheels[b]
                continue
            if not total and p.d.time-self.last>.12:
                # Separate ricochets from new incidents. The quiet gap never
                # counts towards the duration or impulse of an incident.
                self.onset=True
                self.episode+=1
                self.peak_n=self.impulse_ns=self.duration_ms=0.
            total+=f
            k=(int(b),int(a))
            if k not in self.pairs:
                self.pairs[k]=dict(geom_id=int(b),geom=self.names[b],
                    body=p.m.body(p.m.geom_bodyid[b]).name,surface_id=int(a),
                    surface=self.names[a],first_s=float(p.d.time),
                    peak_n=0.,normal_n=[0.]*16)
            pair=self.pairs[k]
            pair['normal_n'][self.steps-1]+=f
            if f>pair['peak_n']:
                pair.update(peak_n=f,peak_s=float(p.d.time),xyz=c.pos.tolist(),
                            abs_normal_z=abs(float(c.frame[2])))
            if f>self.peak_n:
                self.peak_n=f
                self.part=self.alias.get(self.names[b],self.names[b])
                self.surface=self.names[a]
        self.both+=int(both==3)
        if total:
            self.active=True
            self.loaded+=1
            self.last=float(p.d.time)
            self.duration_ms+=1000*self.dt
            self.impulse_ns+=total*self.dt

    def snapshot(self):
        pairs=list(self.pairs.values())
        for pair in pairs:
            forces=pair['normal_n']
            pair['duration_ms']=sum(x>0 for x in forces)*self.dt*1000
            pair['impulse_ns']=sum(forces)*self.dt
        return dict(contacts=pairs,dt_s=self.dt,steps=self.steps,
                    both_loaded_ms=self.both*self.dt*1000,face_wheel_bits=self.wheel_faces,
                    duration_ms=self.loaded*self.dt*1000,episode=self.episode if self.active else None,
                    impulse_ns=sum(a['impulse_ns'] for a in pairs),
                    motor_peak_nm=self.motor_peak)


def attach(s):
    """Install once after skill wiring. Leave p.monitor available for scoring."""
    if hasattr(s,'trace9'):return s
    ledger=s.trace9=Contacts(s)
    observe=s.footing.observe
    tick=s.tick

    def sample(p):
        observe(p)
        ledger.observe(p)

    def measure():
        ledger.begin()
        return tick()

    s.footing.observe=sample
    s.tick=measure
    return s


def details(s):
    climb=getattr(s,'perch',None)
    recover=getattr(s,'recovery9',None)
    def fields(obj,keys):
        return {k:getattr(obj,k,None) for k in keys.split()}
    return dict(
        climb=fields(climb,'armed k state reason start armed_at confidence blocked_drop'),
        recovery=fields(recover,'state reason active attempts tick_count unconfirmed'),
        enabled=bool(s.op.enabled),trial=bool(getattr(s.driver,'using_trial',False)),
        locked=bool(s.guard),unconfirmed=bool(getattr(recover,'unconfirmed',s.event=='UNCONFIRMED')),
        models=getattr(s,'trace9_models',None),
        seed=getattr(s,'preview_seed',None),applied=s.last_u.tolist())


def _scalar(x):
    if isinstance(x,np.generic):return x.item()
    if isinstance(x,np.ndarray):return x.tolist()
    raise TypeError(type(x).__name__)


class Trace9(Trace7):
    """One unique incident window per request, launch, impact burst or lock.

    A window starts up to 1.4 s before its marker. Frame buffers are bounded
    even when the operator keeps a key pressed or the chassis rests on a pad.
    Scene changes and close flush pending windows including partial ones.
    """

    def __init__(self,folder):
        super().__init__(folder)
        self.session=datetime.now().strftime('%Y%m%d_%H%M%S_')+uuid4().hex[:10]
        self.counter=0
        self.windows=[]
        self.encoded=deque(maxlen=270)
        self.previous={}
        self.last_path=None
        self.last_contact=-1e9

    def key(self,key,down):
        if key=='F':self.edges.append(('+' if down else '-')+'F')
        else:super().key(key,down)

    def frame(self,s):
        # Reuse all legacy telemetry, including V7 and landing fields. Disable
        # the legacy timed flush before it can emit a partially populated row.
        self.pending.clear()
        self.until=None
        super().frame(s)
        self.pending.clear()
        self.until=None
        row=self.rows[-1]
        v=details(s)
        row['v9']=v
        if hasattr(s,'landing11'):
            row['v11']=dict(landing=s.landing11,cushion_scale=s.cushion_scale11,
                            rise_quiet=s.rise_quiet11,side_recovery=s.side11.engaged,
                            climb_starts=s.perch.count,chain_ticks=s.perch.cool,
                            lowering=s.perch.lowering)
        v['session']=self.session
        v['wall_time']=datetime.now().astimezone().isoformat(timespec='milliseconds')
        v.update(s.trace9.snapshot())
        prev=self.previous
        state=dict(climb=v['climb']['state'],recovery=v['recovery']['state'],
                   guard=bool(s.guard),mode=s.phase,event=s.event,
                   active=bool(v['recovery']['active']))
        v['changes']={k:value for k,value in state.items() if prev.get(k)!=value}
        self.previous=state

        tags=[]
        for edge in row['keys']:
            if edge=='+F':tags.append('F')
            if edge=='+7':tags.append('jump')
            if edge=='+R':tags.append('power')
        if state['climb']!=prev.get('climb') and state['climb'] not in ('idle',None) and 'F' not in tags:
            tags.append('climb_'+state['climb'])
        if state['mode']=='JUMP' and prev.get('mode')!='JUMP' and 'jump' not in tags:
            tags.append('takeoff')
        if s.trace9.onset:
            tags.append('contact')
            self.last_contact=row['t']
        elif s.trace9.active and s.op.enabled and row['t']-self.last_contact>=5.:
            # Continue a long jam even when no further keys arrive. Do not
            # stream idle, unpowered contact forever.
            tags.append('contact_continued')
            self.last_contact=row['t']
        if s.guard and not prev.get('guard'):tags.append('guard')
        if prev.get('guard') and not s.guard and s.op.enabled:tags.append('guard_cleared')
        if state['active'] and not prev.get('active'):tags.append('recovery')
        if prev.get('active') and not state['active']:tags.append('recovery_end')
        if v['unconfirmed'] and 'event' in v['changes']:tags.append('unconfirmed')
        t=row['t']
        v['markers']=[]
        for tag in tags:
            self.counter+=1
            label=f'{self.counter:05}_{tag}'
            v['markers'].append(label)
            self.windows.append((label,t-1.4,t+3.8))
        # Snapshot mutable arrays once per frame, even for overlapping incidents.
        try:
            data=json.dumps(row,ensure_ascii=False,separators=(',',':'),
                            default=_scalar,allow_nan=False).encode('utf-8')
            self.encoded.append((t,data))
        except (ValueError,TypeError) as error:
            self.warning=f'Invalid V9 trace sample at {t}: {error}'
        self._emit(t)

    def _emit(self,now):
        while self.windows and now+1e-7>=self.windows[0][2]:
            label,lo,hi=self.windows.pop(0)
            path=self.directory/f'{self.session}_{label}.json'
            try:
                self.directory.mkdir(parents=True,exist_ok=True)
                frames=(data for t,data in self.encoded if lo-1e-7<=t<=hi+1e-7)
                with path.open('xb') as f:
                    f.write(b'[')
                    f.write(b',\n'.join(frames))
                    f.write(b']')
                self.last_path=path
            except OSError as error:
                self.warning=f'Cannot save V9 incident {label}: {error}'

    def flush(self):
        self._emit(float('inf'))
