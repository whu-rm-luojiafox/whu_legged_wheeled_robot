"""Independent operator timing checks in the same scenes as the viewer."""
import json
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
import argparse
from check_drive6 import Score, summary
from explore6 import Preview, STAIRS
from drive import ROOT
import numpy as np

def one(job):
    course, seed, wait, h5, fast, *height = job
    hold = height[0] if height else 0
    if len(height)>1 and height[1]:
        from explore61 import Preview61
        s=Preview61(h5).controller(course,seed)
    else:
        s=Preview(h5=h5).controller(course,seed)
    p = s.p
    log = p.monitor = Score(p, 'up02')
    if course in STAIRS:
        for i in range(1,STAIRS[course]):
            log.target = p.m.geom(f'riser{i}').id
            log.surfaces.add(log.target)
    goal = p.m.geom(log.target).pos[0]-p.m.geom(log.target).size[0]+.20
    rows = []
    guard = False
    for k in range(-wait,180):
        if hold and k == -wait:s.key('X')
        if hold and k == -wait+hold:s.key('X', False)
        if k == 0:
            if fast:s.key('SHIFT')
            s.key('W')
        s.tick()
        guard |= s.guard
        x = p.d.xmat[p.base]
        v = p.d.qvel[:2]@x[[0,3]]/max(.01,np.linalg.norm(x[[0,3]]))
        rows.append([min(p.d.xpos[p.wheels,0]),v,p.d.qvel[5],p.tilt()])
    tail = np.array(rows[-15:])
    crossed = bool(tail[:,0].min() > goal)
    support = sum(log.support)/log.support.maxlen
    checks = dict(guard=not guard, progress=crossed, tilt=tail[:,3].max()<=6 and np.max(np.array(rows)[:,3])<=45,
                  speed=np.abs(tail[:,1]-(2.2 if fast else 2.)).mean()<=.35, yaw=np.abs(tail[:,2]).mean()<=.5,
                  support=support>=.8, no_jump=s.button.count==0, drive=s.phase=='DRIVE' and s.drop_index<0)
    failed = [key for key,val in checks.items() if not val]
    return dict(reference=h5,hold_x=hold,height_cm=round(s.op.length*100,2),course=course,seed=seed,wait=wait,h5=h5,fast=fast,ok=not failed,
                clean=not failed and not log.n,body=bool(log.n),guard=bool(guard),crossed=crossed,
                fail=failed,body_ms=log.n*log.dt*1000,first_body=log.first,support=support,
                stuck=not crossed and bool(abs(tail[:,1].mean())<.3))

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--height',action='store_true')
    parser.add_argument('--v61',action='store_true')
    args=parser.parse_args()
    if args.v61:
        from explore61 import Preview61
        current=Preview61()
        prefix=('V6','V61')
    else:
        current=Preview()
        prefix=('H5','V6')
    if args.height:
        jobs=[(key,seed,100,h5,False,hold,args.v61) for h5 in (True,False) for key in 'LU'
              for hold in (0,33,46,60) for seed in range(31,36)]
        with ProcessPoolExecutor(4) as pool: rows=list(pool.map(one,jobs))
        report=dict(sha256=sha256(current.model.read_bytes()).hexdigest(),rows=rows,
                    criteria='Hold X for N ticks from reset. W after 100 ticks for 3.6 s, no SHIFT or 7. Same 5 seeds at each height.')
        for h5 in (True,False):
            for key in 'LU':
                for hold in (0,33,46,60):
                    g=[r for r in rows if r['course']==key and r['h5']==h5 and r['hold_x']==hold]
                    name=prefix[0 if h5 else 1]+'_'+key+'_'+str(g[0]['height_cm'])
                    report[name]=summary(g)
                    print(name,report[name]['clean'],'/',len(g),'body',report[name]['body'],flush=True)
        with (ROOT/'results'/('height6_'+report['sha256'][:12]+'.json')).open('x') as f:
            json.dump(report,f,indent=2,allow_nan=False)
        raise SystemExit(0)
    jobs=[(key,seed,wait,h5,fast,0,args.v61) for h5 in [True,False] for key in 'KPYLU'
          for seed,wait,fast in [(31,100,False),(31,0,False),(31,44,False),(32,82,False),
                                (33,128,False),(34,15,True),(35,72,True),(36,115,True)]]
    with ProcessPoolExecutor(4) as pool:rows=list(pool.map(one,jobs))
    report=dict(sha256=sha256(current.model.read_bytes()).hexdigest(),rows=rows,
                criteria='Same physical scenes as the preview. Hold W for 3.6 s after wait ticks. No 7. Three fast cases use Shift. See check_preview6.py.')
    for h5 in (True,False):
        for key in 'KPYLU':
            g=[r for r in rows if r['course']==key and r['h5']==h5]
            name=prefix[0 if h5 else 1]+'_'+key
            report[name]=summary(g)
            print(name, report[name]['clean'],'/',len(g), 'nominal',g[0]['clean'],g[0]['fail'],flush=True)
    with (ROOT/'results'/('preview6_'+report['sha256'][:12]+'.json')).open('x') as f:
        json.dump(report,f,indent=2,allow_nan=False)
