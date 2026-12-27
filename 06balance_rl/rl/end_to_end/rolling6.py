"""Capture continuous H5 flat driving states for resets before blind encounters."""
import numpy as np
from drive import selected
from manual_v5 import ManualV5

def capture(path):
    rows=[]
    for j,h in enumerate([.22,.20,.26,.22,.30,.32,.18,.24,.22,.28]):
        s=ManualV5('1',seed=606270+j)
        s.op.length=h
        for k in range(-95,118):
            if k==0:
                if j in (3,4,6,9):s.key('SHIFT')
                s.key('W')
            s.tick()
            if k in (51,63,74,85,93,98,102,106,110,117):
                d=s.driver
                assert not s.guard and s.phase=='DRIVE'
                rows.append(np.r_[s.p.d.qpos,s.p.d.qvel,s.last_u,
                    d.ref,d.speed,d.height,d.heading,s.op.drive_speed])
    np.save(path,np.array(rows,dtype='f'))
