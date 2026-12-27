"""Small rolling log for diagnosis of a manual simulator run. No policy inputs."""
from collections import deque
from pathlib import Path
import json

class MotionTrace:
    def __init__(self,directory=None):
        self.directory=Path(directory) if directory else Path(__file__).resolve().parents[2]/'results'
        self.rows=deque(maxlen=260)
        self.edges=[]
        self.pending=set()
        self.until=None
        self.warning=''
        self.in_contact=False
        self.last_hop=0

    def key(self,key,down):
        if key in ('W','S','A','D','Q','E','X','C','Z','R','SHIFT','7',' '):
            self.edges.append(('+' if down else '-')+key)
            if key=='7' and down:
                self.pending.add('jump')
                self.until=None

    def frame(self,s):
        p=s.p
        t=p.d.time
        f=s.footing
        vx=p.d.qvel[:2]@p.d.xmat[p.base,[0,3]]
        # Re-arm a trace after a previous one was flushed during a long hold.
        # Do not extend the deadline at every hop or the log will never save.
        if s.button.count>self.last_hop:
            self.pending.add('jump')
        self.last_hop=s.button.count
        gyro=p.d.sensor('chassis_gyro').data
        accel=p.d.sensor('chassis_accel').data
        m=p.d.xmat[p.base]
        support=getattr(s,'support',None)
        estimate=({k:bool(getattr(support,k)) for k in ('airborne','landed','ready','fault')}
                  if support is not None else None)
        # Keep the unrounded pre-launch state for offline incident analysis.
        # The simulator only writes these values. No action reads this log.
        raw=drive_state=None
        if support is not None and (s.phase=='PRELOAD' or s.phase=='DRIVE'):
            raw=dict(qpos=p.d.qpos.tolist(),qvel=p.d.qvel.tolist(),
                     warmstart=p.d.qacc_warmstart.tolist(),ctrl=p.d.ctrl.tolist())
            d=s.driver
            if d and d.active and s.phase=='DRIVE' and hasattr(s,'drop_index'):
                drive_state=dict(ref=float(d.ref),heading=float(d.heading),speed=float(d.speed),
                                 turn=float(d.turn),height=float(d.height),length=float(s.op.length),
                                 frames=d.frames.tolist(),applied=s.last_u.tolist(),
                                 unloaded=s.unloaded,drop_delay=s.drop_delay)
        self.rows.append(dict(t=round(t,5),course=s.course,keys=self.edges,mode=s.phase,
            drive_state=drive_state,
            version=getattr(s,'version','manual4' if support is not None else 'legacy'),
            descent_tick=getattr(s,'drop_index',-1),descent_count=getattr(s,'drop_count',0),
            chain=bool(getattr(s,'chain_active',False)),actual_contact=f.current,
            cruise_assist=bool(getattr(s,'impact_response',False) and s.phase=='JUMP'),
            severe=bool(getattr(s,'severe',False)),rearm_ticks=getattr(s,'upright',0),
            plant_state=raw,preparation_ticks=getattr(s,'preparing',None),
            trim=getattr(s,'trim',None),jump_mode=getattr(s,'mode',None),
            action_time=getattr(s,'jump_time',None),
            event=s.event,notice=s.notice if s.notice_ticks else '',hops=s.button.count,held7=s.button.down,
            xyz=p.d.qpos[:3].round(4).tolist(),vx=round(float(vx),4),ref=round(float(s.op.speed),4),
            tilt=round(p.tilt(),3),pitch_rad_s=round(float(gyro[1]),4),
            gyro=gyro.round(5).tolist(),accel=accel.round(5).tolist(),
            gravity=[round(float(v),6) for v in (-m[6],m[8],m[7])],estimate=estimate,
            joints=p.d.qpos[p.qp].round(5).tolist(),
            rates=p.d.qvel[p.qv].round(5).tolist(),
            wheel_z=round(s.wheel_bottom,4),gap=None,launch_route=None,
            yaw=round(float(s.op.yaw),5),height=round(float(s.op.height),4),
            roll_sin=round(float(p.d.xmat[p.base,7]),5),brake_frame=s.stop_tick,
            forward_lock=s.forward_lock,held=sorted(s.op.held),
            both_ms=round(1000*f.loaded*p.m.opt.timestep,2),hit_ms=round(1000*f.frame_run*p.m.opt.timestep,2),
            peak_point_n=round(f.worst,1),part=f.name,guard=s.guard))
        self.edges=[]
        if 'jump' in self.pending and self.until is None:self.until=t+3.8
        contact=s.phase in ('DRIVE','JUMP','PRELOAD','ARMED','LAND') and f.frame_run>0
        if contact and not self.in_contact and 'contact' not in self.pending:
            self.pending.add('contact')
            self.until=max(self.until or t,t+1.6)
        self.in_contact=contact
        if self.until is not None and t>=self.until:self.flush()

    def flush(self):
        if not self.pending or not self.rows:return
        try:
            text=json.dumps(list(self.rows),ensure_ascii=False,allow_nan=False)
            for event in self.pending:
                (self.directory/f'last_{event}.json').write_text(text,encoding='utf-8')
        except (OSError,ValueError) as exc:
            self.warning=f'Simulator log unavailable: {exc}'
        self.pending.clear()
        self.until=None
