"""End-to-end keyboard tests. Count real flights independently of the request count."""
import json
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from live_control import Live,assist,twin
from drive import ROOT

def trial(case):
    course,n,shift,release,sign,seed,mu,gas=case
    old=twin.SPAWN
    if course=='T': twin.SPAWN=(sign*abs(old[0]),0.,0. if sign<0 else np.pi)
    try:s=Live(course,seed=seed,friction=mu)
    finally:twin.SPAWN=old
    p=s.p
    p.m.actuator_biasprm[6:8,0]=gas
    if course=='T':
        for _ in range(n):s.tick()
        s.key('W')
        if shift:s.key('SHIFT')
        for _ in range(65):
            if s.gap<.85:break
            s.tick()
    elif n<0:
        for _ in range(-n):s.tick()
    else:
        s.key('W')
        if shift:s.key('SHIFT')
        for _ in range(n):s.tick()
    key=p.d.time
    vx=round(float(p.d.qvel[0]),3)
    before=p.d.qpos.copy()
    s.key('7')
    s.key('7') # duplicate glfw PRESS
    assert np.array_equal(before,p.d.qpos)
    first=lift=None
    impact=False
    tilt=0.
    flights=0
    up=False
    peaks=[]
    expect=int(release>=85)+1
    for i in range(228):
        if i==release:s.key('7',False)
        if course=='T' and s.phase=='JUMP' and s.index==30:s.key('W',False)
        if course=='F' and i==48:s.key('W',False)
        if course=='1' and i==155:s.key('W',False)
        s.tick()
        if s.jump_time is not None:
            if first is None:first=round(1000*(s.jump_time-key))
            if lift is None and s.lift_time is not None:lift=round(1000*(s.lift_time-key))
            impact|=s.footing.impact
            tilt=max(tilt,p.tilt())
            above=s.wheel_bottom-s.launch_z
            if not up and s.footing.free>=16 and above>.012:
                up=True
                flights+=1
                peaks.append(above)
            if up:
                peaks[-1]=max(peaks[-1],above)
                if s.footing.loaded>=4:up=False
        if tilt>42:break
    deck=True
    if course=='T':
        # Release at or before frame 22 is cancellable. Later releases
        # arrive after the second impulse has already been committed.
        expect=1+int(first is not None and release*20>first+440)
        deck=(s.ledge is not None and assist.supported(p,s.ledge) and s.event=='TOP'
              and not p.monitor.face and ((-.75<s.gap<-.1) if expect==1 else -s.gap>1.08))
    ok=(s.button.count==expect==flights and s.phase=='DRIVE' and tilt<25 and p.tilt()<6
        and not impact and deck and peaks and min(peaks)>.20)
    return dict(course=course,n=n,shift=shift,release=release,sign=sign,seed=seed,mu=mu,gas=gas,
                vx=vx,wait_ms=first,key_to_lift_ms=lift,expected=expect,commands=s.button.count,
                flights=flights,peaks=np.round(peaks,4).tolist(),impact=bool(impact),tilt=round(tilt,3),
                end=round(p.tilt(),2),event=s.event,ok=bool(ok))

def interruptions():
    for scene in ('1','F'):
        for order in ('7','7W','W7'):
            s=Live(scene)
            for key in order:s.key(key)
            s.key('7',False)
            for i in range(150):
                if i==60:s.key('W',False)
                s.tick()
            assert s.button.count==1 and s.peak>.20 and not s.footing.impact and s.p.tilt()<6.
    for key in ('R',' ','A','S','Q','W'):
        s=Live()
        s.key('W')
        for _ in range(5):s.tick()
        s.key('7')
        assert s.flat_wait
        s.key(key,key!='W')
        assert not s.flat_wait and not s.button.repeat
        for _ in range(55):s.tick()
        assert s.jump_time is None
    for mode in ('release','no_load','contact'):
        s=Live('T')
        s.key('W')
        s.key('7')
        for _ in range(100):
            s.tick()
            if s.phase=='JUMP' and s.index==22:break
        assert s.footing.touch is not None
        if mode=='release':s.key('7',False)
        if mode=='no_load':s.footing.loaded=0
        if mode=='contact':s.footing.impact=True
        s.tick()
        assert s.shelf_stop and s.button.count==1
    print('PASS cancellation, key-up and injected landing interlocks')

if __name__=='__main__':
    interruptions()
    cases=[('1',n,b,3,-1,31,1.,100.) for n in (-60,0,2,5,12,20,22,23,30,40,50,60,64,65,67,70,76,81,90,95,103,110,130) for b in [False,True]]
    cases+=[('1',n,False,up,-1,31,1.,100.) for n in (-60,25,110) for up in (19,50,190)]
    cases+=[('F',n,False,3,-1,31,1.,100.) for n in (-70,0,25,45,61,75,95,110)]
    cases+=[('T',n,b,up,sign,31,1.,100.) for sign in (-1,1) for n in [0,35,75,160] for b in [False,True] for up in (3,32,95)]
    cases+=[('T',i*8,False,3,(-1)**i,6310+i,(.94,1.05,.98,1.02)[i%4],(98,100,102)[i%3]) for i in range(16)]
    with ProcessPoolExecutor(max_workers=6) as pool:
        rows=list(pool.map(trial,cases))
    (ROOT/'results/jump_button.json').write_text(json.dumps(rows,indent=2,allow_nan=False))
    print('PASS',sum(r['ok'] for r in rows),'/',len(rows))
    for r in rows:
        if not r['ok']:print(r)
    assert all(r['ok'] for r in rows if r['seed']==31)
