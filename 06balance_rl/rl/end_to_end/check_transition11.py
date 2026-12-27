"""Inject estimator states into a simulated standing jump, never into live operation."""
import json,tempfile
from pathlib import Path
from explore11 import Preview11,Trace9

def check():
    view=Preview11()
    for expected in ('NO_TOUCH','UNSTABLE','FAULT','EARLY_LOCK'):
        s=view.controller('1',31)
        for _ in range(90):s.tick()
        s.key('7')
        for _ in range(60):
            s.tick()
            if s.phase=='LAND':break
        assert s.phase=='LAND'
        s.support.update=lambda *a,**kw:None
        s.support.landed=expected in ('UNSTABLE','EARLY_LOCK')
        s.support.fault=expected=='FAULT'
        s.support.ready=False
        if expected=='EARLY_LOCK':s.guard=True
        else:s.since_launch=124
        s.index=48
        ref=s.driver.ref
        s.tick()
        assert s.guard and not s.button.down and not s.button.repeat
        assert s.phase=='DRIVE' and not s.motion and s.driver.ref==ref
        assert s.landing11==('UNSTABLE' if expected=='EARLY_LOCK' else expected)
        s.key('W')
        s.key('7')
        s.key('F')
        assert not s.op.held and not s.perch.armed and not s.button.down
        if expected=='FAULT':
            for _ in range(40):s.tick()
            assert s.guard and s.severe and not s.recovery9.active
        s.key('R')
        assert not s.op.enabled and s.saved_length==s.op.length==.22
        assert not s.guard and s.landing11=='IDLE'

    s=view.controller('1',31)
    for _ in range(75):s.tick()
    s.key('W')
    for _ in range(35):s.tick()
    s.key('F')
    assert s.perch.armed and 'W' in s.op.held
    s.tick()
    assert '静置' not in view.operator_panel(s,[])[2]
    with tempfile.TemporaryDirectory() as folder:
        trace=Trace9(Path(folder))
        trace.key('F',True)
        trace.frame(s)
        trace.flush()
        assert json.loads(next(Path(folder).glob('*.json')).read_bytes())[0]['v11']['landing']=='IDLE'
    s.key('R')
    assert not s.op.enabled and s.saved_length==s.op.length==.22 and not s.perch.armed
    print('PASS landing states, guard, repeat veto, rolling F, R, V11 logging')

if __name__=='__main__':check()
