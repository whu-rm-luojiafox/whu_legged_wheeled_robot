"""Offline probe only. Force each prior separately in flat-ground simulation."""
from check_manual_routes import *
from manual_live import ManualLive,RAMP,CRUISE
def test(job):
 n,mode,v=job
 with patch.object(ManualLive,'launch_mode',lambda s:mode):
  r=trial((Case('transition',speed=v,drive_ticks=n),0,25862))
 return n,mode,v,r['ok'],r['peak_tilt'],r['arcs'][0]['rise_m'] if r['arcs'] else 0.
if __name__=='__main__':
 with ProcessPoolExecutor(max_workers=4) as pool:
  rows=list(pool.map(test,[(n+d,m,v) for v,d in [(2.,0),(2.2,7)] for n in range(67,99,2) for m in (RAMP,CRUISE)]))
 for a,b in zip(rows[::2],rows[1::2]):print(*a[:1],*a[2:],*b[3:])
