"""Input routing regressions. Neither training resets nor scripted vehicle poses."""
import numpy as np
from live_control import Live,SPAWNS
from step_assist import find_ledge

def drive(course='9'):
    s=Live(course)
    s.key('W')
    s.key('SHIFT')
    return s

def until(s,test,n=235):
    for _ in range(n):
        if test():return
        s.tick()
    raise AssertionError((s.phase,s.gap,s.op.speed,s.notice,s.event))

def test():
    s=drive()
    for _ in range(55):s.tick()
    # The old speed-up attempt armed at this tick then discarded the request.
    before=s.p.d.qpos.copy()
    s.key('7')
    assert s.phase=='ARMED'
    s.key('7')
    assert np.array_equal(before,s.p.d.qpos)
    until(s,lambda:s.phase=='PRELOAD')
    assert s.op.speed>2.19
    s.key('W',False)
    until(s,lambda:s.event=='TOP')
    assert not s.p.monitor.body and not s.p.monitor.face
    print('PASS early 7, repeat suppression and brake request')
    s=drive()
    until(s,lambda:s.ready)
    s.key('7')
    s.key('W',False)
    s.tick()
    assert s.phase=='DRIVE' and s.event=='CANCELLED' and s.jump_time is None
    s=drive()
    until(s,lambda:s.gap<s.goal_gap-.115)
    assert s.jump_time is None
    s.key('7')
    assert s.phase=='ARMED' and s.quick
    until(s,lambda:s.phase=='JUMP')
    assert .65<s.last_gap<.76 and not len(s.heights)
    s.key('W',False)
    until(s,lambda:s.event=='TOP')
    assert not s.p.monitor.body and not s.p.monitor.face
    s=drive()
    until(s,lambda:s.gap<.60)
    s.key('7')
    assert s.phase=='DRIVE' and s.event=='TOO_LATE' and s.jump_time is None
    print('PASS no auto jump, release to cancel, explicit late notice')
    s=drive()
    until(s,lambda:s.ready)
    s.key('7')
    s.key('R')
    assert s.phase=='OFF' and s.jump_time is None
    print('PASS disable while armed')
    # Start free-drive at a known section of CAD, without modifying the running plant.
    old=SPAWNS['F']
    try:
        SPAWNS['F']=(5.77,.20,np.pi/2)
        s=drive('F')
    finally:
        SPAWNS['F']=old
    until(s,lambda:s.p.d.qpos[1]>2.8)
    assert find_ledge(s.p) is not None
    s.key('7')
    s.key('7',False)
    until(s,lambda:s.phase=='PRELOAD')
    assert s.short_deck
    s.key('W',False)
    for _ in range(195):s.tick()
    assert s.p.monitor.ok and not s.p.monitor.body and not s.p.monitor.face and s.p.tilt()<6.
    print('PASS F red-road approach, manually armed at speed')
    s=drive('F')
    for _ in range(116):s.tick()
    if find_ledge(s.p) is None:
        s.key('7')
        assert not s.stair
        print('PASS F flat jump fallback')
if __name__=='__main__':test()
