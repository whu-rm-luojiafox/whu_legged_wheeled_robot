"""Short counterfactuals from a stored DRIVE frame. Keep key events identical."""
from check_block71 import *
from lip71 import mild,pulse

def sample(job):
    c,amp,swing=job
    s=original()
    attach(s,default(),'release')
    d=s.driver
    control=d.step
    start=[]
    def study(p,*args,**kwargs):
        if not start and mild(p,d):start.append(p.d.time)
        u=control(p,*args,**kwargs)
        if start:return pulse(u,round((p.d.time-start[0])/.02),amp,swing)
        return u
    d.step=study
    r=run(s,start=37,stop=138,**c)
    return dict(**c,a=amp,c=swing,start=start,**r)
if __name__=='__main__':
    out=ROOT/'results/lip71.json'
    if out.exists():raise FileExistsError(out)
    cases=list(scenarios(6))
    jobs=[(cases[i],a,c) for a,c in [(0.,0.),(.035,0.),(.07,0.),(.115,0.),(.075,-.055),(.075,.055),(.13,.055)]
          for i in (0,1,3,4,6)]
    with ProcessPoolExecutor(4) as pool:rows=list(pool.map(sample,jobs))
    for j in range(0,len(rows),5):
        g=rows[j:j+5]
        print(g[0]['a'],g[0]['c'],[(round(r['peak_tilt']),r['ms'],round(r['peak']),r['end'][1]) for r in g])
    with out.open('x') as f:json.dump(rows,f,indent=2)
