"""Bounded interlock, power-off and re-authorisation checks in simulation."""
from climb11_cases import setup,approach,tap,ROOT,climb11
import json

CASE=(31,1.76,0.,1.,100.,False,False,24,0.)

def controls(mode='base'):
    s=setup(CASE,mode,extended=True)
    for _ in range(100):s.tick()
    tap(s,'F')
    s.key('D')
    assert s.perch.armed and abs(s.command_input()[1])<=.42
    s.key('D',False)
    tap(s,'F')
    assert not s.perch.armed and s.op.length==climb11.REST
    tap(s,'F')
    s.key('W')
    s.key('W',False)
    assert not s.perch.armed and s.op.length==climb11.REST
    tap(s,'F')
    tap(s,'7')
    assert not s.perch.armed and s.phase in ('PRELOAD','JUMP')

    s=setup(CASE,mode,extended=True)
    for i in approach(s,CASE):
        s.tick()
        if s.perch.k==4:break
    assert s.perch.k==4
    tap(s,'R')
    tap(s,'F')
    assert not s.op.enabled and not s.perch.armed and s.op.length==climb11.REST
    original=s.p.substep
    force=[]
    def observe():
        original()
        force.append(float(abs(s.p.d.actuator_force[:6]).max()))
    s.p.substep=observe
    for _ in range(25):s.tick()
    assert max(force)==0. and len(force)==400

    for stage in ('approach','active','window','lowering'):
        s=setup(CASE,mode,extended=True)
        a=s.perch
        for i in approach(s,CASE):
            s.tick()
            if ((stage=='approach' and a.armed and s.op.height>.275 and not a.count)
                or (stage=='active' and a.state=='active' and a.k==4)
                or (stage=='window' and a.cool>0)
                or (stage=='lowering' and a.lowering and .23<s.op.height<.30)):break
        else:raise AssertionError(stage)
        if stage=='lowering':
            tap(s,'R')
            assert not s.op.enabled
        elif stage=='window':s.key('W',False)
        else:tap(s,'F')
        assert not a.armed and not a.lowering and not a.cool and s.op.length==climb11.REST

    s=setup(CASE,mode,extended=True)
    peak=0
    for i in approach(s,CASE):
        s.tick()
        a=s.perch
        peak=max(peak,a.count)
        if a.state=='handoff' and not a.lowering:break
    assert peak==1 and a.state=='handoff' and abs(s.op.height-climb11.REST)<.002
    tap(s,'F')
    assert a.armed and not a.count
    return dict(mode=mode,power_off_check=max(force),substeps=len(force),peak=peak,
                handoff_height=s.op.height,checks=['steer','cancel_F','release_W','7','R',
                                                'F_while_off','low_handoff','rearm_F',
                                                'cancel_approach','cancel_active','cancel_window','R_lowering'])

if __name__=='__main__':
    print(json.dumps(controls(),default=float))
