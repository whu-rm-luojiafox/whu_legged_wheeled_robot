"""Grid search on native reconstructed forward landing, not PPO training."""
from replay5 import *
from concurrent.futures import ProcessPoolExecutor
def measure(magnitude):
    s=ManualLive('F')
    cmd=s.command
    def move():
        u,on=cmd()
        if s.phase=='JUMP' and 5<=s.index-1<9:
            u=u+np.array([magnitude,0.,magnitude]*2)
        return u,on
    s.command=move
    out=[]
    for dx,dy in [(0,0),(-.004,.002),(.004,-.002),(-.009,-.006),(.009,.006),(.004,.008),(-.004,-.008)]:
        rows=restore(s,'nose',(dx,dy))
        worst=0.
        for j in range(104):
            for edge in rows[j]['keys']:s.key(edge[1:],edge[0]=='+')
            s.tick()
            worst=max(worst,s.p.tilt())
            if s.guard or worst>32 or s.footing.impact:break
        out.append([round(worst,1),bool(s.footing.impact),s.event,s.guard])
    ok=[not contact and event=='BALANCED' and not guard and tilt<25 for tilt,contact,event,guard in out]
    print(magnitude,ok[0],sum(ok),flush=True)
    return dict(offset=magnitude,passed=sum(ok),original=ok[0],data=out)
if __name__=='__main__':
    with ProcessPoolExecutor(3) as pool: rows=list(pool.map(measure,[0,.048,.064,.076,.084,.09,.096,.10,.104,.11,.12,.132]))
    (ROOT/'results/cruise5_sweep.json').write_text(json.dumps(rows))
