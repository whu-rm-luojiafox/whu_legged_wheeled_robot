"""One physical key press can authorize at most two impulses. Simulation clock only."""
from collections import deque
import numpy as np
import mujoco as mj

class JumpButton:
    def __init__(self):
        self.reset()

    def reset(self):
        self.down=False
        self.since=None
        self.count=0
        self.repeat=False

    def press(self,now):
        if self.down:return False
        self.down=True
        self.since=now
        self.count=0
        self.repeat=True
        return True

    def release(self):
        self.down=False
        self.repeat=False

    def allows_second(self,now):
        return self.down and self.repeat and self.count==1 and now-self.since>=.20-1e-8

    def launch(self):
        self.count+=1
        if self.count>=2:self.repeat=False

class Footing:
    """Simulation-only load and impact diagnostics. Contact truth never enters the actor."""
    def __init__(self,p):
        self.surfaces=p.surfaces if p.field else {p.floor_id,p.step_id}
        self.wheels={int(g):1<<i for i,g in enumerate(p.wheel_geoms)}
        self.force=np.empty(6)
        self.reset()

    def reset(self):
        self.recent=deque(maxlen=48)
        self.worst=0.
        self.last=None
        self.name=self.current=''
        self.run=self.frame_run=self.longest=self.loaded=self.free=0
        self.impact=False
        self.flew=False
        self.touch=None
        self.airborne=None

    def observe(self,p):
        contact=0.
        load=0
        self.current=''
        for j,c in enumerate(p.d.contact):
            if c.dist>0.:continue
            a,b=c.geom
            if b in self.surfaces:a,b=b,a
            if a not in self.surfaces:continue
            mj.mj_contactForce(p.m,p.d,j,self.force)
            f=float(self.force[0])
            if b in self.wheels:
                if f>1 and abs(c.frame[2])>.80:load|=self.wheels[b]
            elif f>contact:
                contact=f
                self.last=p.d.time
                self.current=p.m.body(p.m.geom_bodyid[b]).name
                if self.current=='base_link':
                    x=(c.pos-p.d.xpos[p.base])@p.d.xmat[p.base,[0,3,6]]
                    self.current='nose' if x>.06 else 'tail' if x<-.06 else 'belly'
                if f>self.worst:
                    self.worst=f
                    self.name=self.current
        self.impact|=contact>0
        self.run=self.run+1 if contact>1 else 0
        self.frame_run=max(self.frame_run,self.run)
        self.longest=max(self.longest,self.run)
        self.free=self.free+1 if not load else 0
        self.loaded=self.loaded+1 if load==3 else 0
        self.recent.append(load==3)
        if self.free>=16 and not self.flew:
            self.flew=True
            self.airborne=p.d.time
        if self.flew and self.loaded>=4 and self.touch is None:self.touch=p.d.time
