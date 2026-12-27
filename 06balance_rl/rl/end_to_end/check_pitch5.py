"""Sensitivity of cruise landing on incident neighbourhood. No changes to policy observations."""
from replay5 import *
from manual_v5 import ManualV5
from concurrent.futures import ProcessPoolExecutor
def measure(job):
    k,mode,idx=job
    s=ManualV5('F')
    s.cruise_assist=(mode=='live')
    cmd=s.command
    def motion():
        if mode=='fast' and s.phase=='JUMP' and s.support.landed and s.index>=20:s.index=28
        u,on=cmd()
        if s.phase=='JUMP' and 5<=s.index-1<9 and mode!='live':u=u+np.array([k,0.,k]*2)
        return u,on
    if mode!='live':s.command=motion
    scenarios=[(0.,0.),*np.random.default_rng(156106).uniform(-.025,.025,(18,2))]
    out=[]
    for dx,dy in scenarios[idx::3]:
        rows=restore(s,'nose',(dx,dy))
        s.reset_transitions()
        worst=0.
        for j,r in enumerate(rows):
            for edge in r['keys']:s.key(edge[1:],edge[0]=='+')
            s.tick()
            worst=max(worst,s.p.tilt())
            if s.guard or s.footing.impact:break
        ok=bool(not s.guard and not s.footing.impact and s.event=='BALANCED' and worst<25.)
        out.append(dict(dx=dx,dy=dy,worst=round(worst,2),part=s.footing.name,guard=s.guard,event=s.event,ok=ok))
    return out
if __name__=='__main__':
    import sys
    with ProcessPoolExecutor(3) as pool:
        for k,mode in ([(0.,'live')] if '--live' in sys.argv else [(0.,'original'),(.096,'normal'),(.096,'fast')]):
            results=sum(pool.map(measure,[(k,mode,i) for i in range(3)]),[])
            print(mode,len(results),results[0],sum(r['ok'] for r in results),flush=True)
            (ROOT/f'results/pitch5_{mode}.json').write_text(json.dumps(results,indent=1))
