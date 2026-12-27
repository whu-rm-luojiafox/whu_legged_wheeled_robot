"""Offline pre-event replay helpers. Never imported by the live controller."""
from drive import ROOT
from pathlib import Path
import json
from explore10 import Preview10
from functools import lru_cache
from unittest.mock import patch
import replay5, numpy as np

@lru_cache(16)
def take(n, session='16b1211c3a'):
 if not session.isalnum():raise ValueError(session)
 files=list((ROOT/'results/preview10/guides/candidate').glob(f'*_{session}_{n:05}_*.json'))
 if len(files)!=1:raise FileNotFoundError((session,n))
 return json.loads(files[0].read_bytes())

@lru_cache(None)
def baseline():
 return Preview10()

def restore(n,t,session='16b1211c3a',viewer=None):
 """Restore a drive-state frame and return (controller, subsequent input rows)."""
 rows=take(n,session)
 i=next(i for i,r in enumerate(rows) if abs(r['t']-t)<.001)
 r=rows[i]
 s=(viewer or baseline()).controller(r['course'],r['v9']['seed'])
 with patch.object(replay5,'log',lambda _:rows):
  replay5.restore(s,'=',index=i)
 d=s.driver
 b=r['drive_state'];d.frames[:]=b['frames']
 d.active=True
 s.last_u=np.asarray(b['applied'])
 for k in ('ref','speed','turn','height','heading'):
  setattr(d,k,b[k]);setattr(s.op,k,b[k])
 s.op.target_heading=b['heading'];s.op.length=b['length']
 s.op.drive_speed=2.2 if 'SHIFT' in s.op.held else 2.
 s.unloaded=b['unloaded'];s.drop_delay=b['drop_delay'];s.drop_index=r['descent_tick']
 s.recent_imu=[(v['gravity'][1],v['accel'][2],*v['gyro'],v['gravity'][2]) for v in rows[max(0,i-4):i+1]]
 s.guard=r['guard'];s.severe=r['severe'];s.event=r['event'];s.upright=r['rearm_ticks'];s.drop_count=r['descent_count']
 s.tilt_ticks=0
 for q in rows[i::-1]:
  if q['gravity'][1]>=.955:break
  s.tilt_ticks+=1
 s.recovery9.state=r['v9']['recovery']['state']
 s.recovery9.attempts=r['v9']['recovery']['attempts']
 for k,v in r['v9']['climb'].items():setattr(s.perch,k,v)
 return s,rows[i+1:]
