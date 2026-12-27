"""Simulation-only manual arming and range cues. Not a board sensor."""
import math
import numpy as np
from drive import R,DT

RUNUP=5.4
LATE=.085
PROMPT=1.45
FORWARD_SCAN=np.arange(.0,3.91,.01)

def launch_gap(height,speed):
    # Distance during stance-dependent preload plus time to clear the riser.
    down=max(4,math.ceil((height-.17)/.012))
    return (down+12+17.15)*DT*speed+.42*(height-.22)

def find_ledge(p):
    """Look along both tire lanes in the rendered field. Never trigger automatically."""
    from rmuc2027.field import terrain
    m=p.d.xmat[p.base]
    direction=m[[0,3]].copy()
    direction/=max(np.linalg.norm(direction),.01)
    start=p.d.xpos[p.wheels,:2]
    points=start[:,None,:]+(FORWARD_SCAN[None,:,None]+R)*direction
    ix=np.rint((points[:,:,0]+14)*100).astype(int).clip(0,2800)
    iy=np.rint((points[:,:,1]+8)*100).astype(int).clip(0,1600)
    z=terrain()[iy,ix]
    diff=z[:,5:]-z[:,:-5]
    hits=(diff>.045)&(diff<.225)
    if not hits.any(axis=1).all():return None
    ids=hits.argmax(axis=1)
    if abs(int(ids[0])-int(ids[1]))>7:return None
    surface=z[np.arange(2),ids+5]
    if abs(surface[0]-surface[1])>.04:return None
    for i,t in enumerate(ids):
        if t+70>=z.shape[1] or np.max(abs(z[i,t+6:t+70]-surface[i]))>.045:return None
    at=float(np.max(start@direction)+R+(ids.min()+5)*.01)
    return direction,at,float(surface.mean())

def field_gap(p,ledge):
    forward,at,_=ledge
    return float(at-max(p.d.xpos[p.wheels,:2]@forward)-R)

def supported(p,ledge):
    if not p.field:return field_gap(p,ledge)<-.09 and p.on_top()
    return field_gap(p,ledge)<-.09 and all(
        any(w in c.geom and any(g in p.surfaces for g in c.geom) and c.pos[2]>ledge[2]-.055
            and abs(c.frame[2])>.8 for c in p.d.contact) for w in p.wheel_geoms)

def road_brake(speed):
    import json
    from drive import ROOT
    setting='2.2' if speed>2.1 else '2.0'
    return json.loads((ROOT/'rl/step.json').read_text())['road_brake'][setting]


class Landing:
    """Diagnostic only. Check both tires under load at physics frequency."""
    def __init__(self,p,ledge,paired=False):
        from collections import deque
        self.frames=deque(maxlen=round(.30/p.m.opt.timestep))
        self.allowed=round(.010/p.m.opt.timestep)
        self.ledge=ledge
        self.paired=paired
        self.lower_ticks=0
        self.lower_first=None
        self.crest=False
        self.crest_back=False
        self.axes={int(g):1<<i for i,g in enumerate(p.wheel_geoms)}
        self.deck=p.deck_id if p.field else p.step_id
        self.platforms=p.surfaces if p.field=='F' else {self.deck}
        self.surfaces=p.surfaces if p.field else {p.step_id,p.floor_id}
        self.ok=self.touched=self.body=self.face=False
        self.gap=self.strict=self.longest=self.count=0
        self.fill=0.
        self.force=np.zeros(6)
        self.first=None
        self.first_ok=None

    def observe(self,p):
        import mujoco as mj
        top=lower=0
        body=False
        for j,c in enumerate(p.d.contact):
            a,b=c.geom
            if b in self.surfaces:a,b=b,a
            if a not in self.surfaces or c.dist>0:continue
            if b in self.axes and a not in self.platforms:continue
            mj.mj_contactForce(p.m,p.d,j,self.force)
            if self.force[0]<=0:continue
            if b not in self.axes:
                body=True
                continue
            if self.paired:
                # Distances referenced to the second vertical face, along the approach.
                n,offset,_=self.ledge
                along=c.pos[:2]@n-offset
                if abs(c.frame[:2]@n)>.4:
                    if min(abs(along),abs(along+.8))<.055:self.face=True
                    if abs(along-.15)<.055:self.crest_back=True
                if abs(c.frame[2])>.8 and self.force[0]>1.:
                    deck_z=self.ledge[2]
                    if -.78<along<-.02 and deck_z-.14<c.pos[2]<deck_z-.095:
                        lower|=self.axes[b]
                    if -.01<along<.165 and c.pos[2]>deck_z+.02:self.crest=True
                    if along>.15 and deck_z-.03<c.pos[2]<deck_z+.015:top|=self.axes[b]
                continue
            if abs(c.frame[2])<=.8:
                # The field grid can give lateral contact normals on the approach.
                # Count a riser strike only at the selected face along the approach.
                if p.field=='F':
                    n,offset,_=self.ledge
                    if abs(c.pos[:2]@n-offset)<.06 and abs(c.frame[:2]@n)>.5:self.face=True
                elif p.field=='J':
                    if abs(c.frame[1])>.5:self.face=True
                elif abs(c.frame[0])>.5:self.face=True
                continue
            if p.field=='F':
                if self.ledge is None or c.pos[2]<self.ledge[2]-.055 or field_gap(p,self.ledge)>-.09:continue
            elif p.field=='J':
                if not 5.425<c.pos[1]<7.45:continue
            elif c.pos[2]<p.height-.002:continue
            if self.force[0]>1.:top|=self.axes[b]
        if lower==3:
            self.lower_ticks+=1
            if self.lower_first is None:self.lower_first=p.d.time
        if top and self.first is None:self.first=p.d.time
        self.touched|=top==3
        self.body|=body
        safe=not body and p.d.xmat[p.base,8]>math.cos(math.radians(10.))
        loaded=safe and top==3
        self.strict=self.strict+1 if loaded else 0
        self.longest=max(self.longest,self.strict)
        self.gap=0 if loaded else self.gap+1
        if self.gap>self.allowed or not safe:
            self.frames.clear()
            self.count=0
            return
        if len(self.frames)==self.frames.maxlen:self.count-=self.frames[0]
        self.frames.append(int(loaded))
        self.count+=int(loaded)
        if len(self.frames)==self.frames.maxlen:
            self.fill=max(self.fill,self.count/self.frames.maxlen)
            if self.fill>=.8 and not self.ok and (not self.paired or self.lower_ticks>=8):
                self.ok=True
                self.first_ok=p.d.time
