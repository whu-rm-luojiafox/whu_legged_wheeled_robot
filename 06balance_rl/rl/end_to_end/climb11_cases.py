"""Simulation-only single step and compact two-level obstacle fixtures."""
import os
for key in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS'):
    os.environ[key]='1'
os.environ['CUDA_VISIBLE_DEVICES']='-1'
import numpy as np
import mujoco as mj
from unittest.mock import patch
from functools import lru_cache
import xml.etree.ElementTree as ET
from explore10 import Preview10
from drive import ROOT
import climb11,arena
from audit_climb10 import create
from audit_climb9 import tap

@lru_cache(None)
def view():return Preview10()

def cases(n,seed,double=True):
    rng=np.random.default_rng(seed)
    for i in range(n):
        yield (int(seed+i),float(rng.uniform(1.16,1.61) if double else rng.uniform(1.15,3.65)),
               float(rng.uniform(-2.5,2.5) if double else rng.uniform(-5.,5.)),float(rng.uniform(.92,1.08)),
               float(rng.uniform(96.,104.)),bool(i%5==3),bool(i%7==4),
               (0,14,23,32)[i%4] if double else (0,15,30,40)[i%4],
               float(rng.uniform(.765,.852)) if double else 0.)

def setup(c,mode,diagnose=True,extended=False):
    seed,edge,yaw,mu,gas,boost,steer,wait,depth=c
    initial=arena.spring_model
    def terrain(source):
        xml=initial(source)
        world=xml.find('worldbody')
        base=world.find("geom[@name='step']")
        base.set('size','6 3 .1' if extended else '2 3 .1')
        if depth:
            # Freeze only the fixture's 20 + 15 cm geometry before compilation.
            # Shelf is followed by a short 35 cm lip and the 30 cm deck.
            x=edge+depth
            for part,left,right,h in [('lip11',x,x+.15,.15),('upper11',x+.15,edge+(12. if extended else 4.),.1)]:
                ET.SubElement(world,'geom',dict(base.attrib,name=part,size=f'{(right-left)*.5} 3 {h*.5}',
                              pos=f'{(right+left)*.5} 0 {.20+h*.5}'))
        return xml
    with patch.object(arena,'spring_model',terrain):
        s=create((seed,edge+(4. if extended else 0.),*c[2:7]),'guides',str(view().model.relative_to(ROOT)),diagnose)
    if extended:s.p.edge=edge
    assert abs(s.p.m.geom('step').pos[0]-s.p.m.geom('step').size[0]-edge)<1e-6
    if depth:s.footing.surfaces.update(s.p.m.geom(k).id for k in ('lip11','upper11'))
    if mode!='v10':climb11.attach(s,None if mode in ('base','single') else ROOT/mode,chain=mode!='single')
    return s

def approach(s,c):
    for _ in range(100):s.tick()
    wait=c[-2]
    if not wait:tap(s,'F')
    if c[5]:s.key('SHIFT')
    s.key('W')
    for i in range(295):
        if wait and i==wait:tap(s,'F')
        if c[6] and i in (46,47):s.key('D',i==46)
        yield i
