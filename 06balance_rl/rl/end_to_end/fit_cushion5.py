"""Search a bounded extension and wheel-rate adjustment after takeoff on asymmetric entries."""
from replay5 import *
from concurrent.futures import ProcessPoolExecutor
from manual_v5 import ManualV5
def worker(job):
    i,n=job
    rng=np.random.default_rng(54132+i)
    s=ManualV5('F')
    s.cruise_assist=False
    cmd=s.command
    def motion():
        u,on=cmd()
        if s.phase=='JUMP':
            t=s.index-1
            if 5<=t<9:u=u+np.array([.096,0,.096]*2)
            if low<=t<high:u=u+np.array([c+e,w,c-e]*2)
        return u,on
    s.command=motion
    records=[]
    for _ in range(n):
        low=int(rng.integers(15,22))
        high=int(rng.integers(23,28))
        c,e,w=rng.uniform([-.17,-.04,-8.],[.045,.21,8.])
        scores=[]
        for off in [(0.,0.),*np.random.default_rng(4274).uniform(-.023,.023,(6,2))]:
            rows=restore(s,'nose',off)
            s.reset_transitions()
            worst=0.
            for j in range(122):
                for edge in rows[j]['keys']:s.key(edge[1:],edge[0]=='+')
                s.tick()
                worst=max(worst,s.p.tilt())
                if s.footing.impact or s.guard or worst>25:break
            ok=bool(not s.footing.impact and not s.guard and worst<=25 and s.event=='BALANCED')
            scores.append(ok)
            if not ok and (len(scores)==1 or scores.count(False)>3):break
        if sum(scores)>=3:
            print(i,sum(scores),[low,high,c,e,w],flush=True)
            records.append([sum(scores),low,high,c,e,w])
    return records
if __name__=='__main__':
    with ProcessPoolExecutor(3) as pool:
        fits=sum(pool.map(worker,[(i,45) for i in range(3)]),[])
    (ROOT/'results/cushion5.json').write_text(json.dumps(sorted(fits,reverse=True)))
