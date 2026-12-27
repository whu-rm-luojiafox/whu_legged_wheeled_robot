"""Run through the same controller factory used by the interactive application."""
import argparse
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch
import json
import numpy as np
import check_handoff6 as h
import replay71
from audit7 import scene
from drive import ROOT
from explore71 import Preview71,Trace71

def test_wall(v,action):
    s=v.controller('9',31)
    with TemporaryDirectory() as td:
        log=Trace71(Path(td))
        for k in range(-110,260):
            if k==0:s.key('W')
            s.tick()
            log.frame(s)
            if s.driver.brake:break
        assert s.driver.brake and not s.guard and s.button.count==0
        assert log.rows[-1]['climb71']['hold']
        abort=s.p.d.time
        for _ in range(20):
            s.tick()
            log.frame(s)
        log.flush()
        saved=json.loads((Path(td)/'last_contact.json').read_bytes())
        assert all('climb71' in r for r in saved)
        assert any(r['climb71']['hold'] for r in saved)
        if action=='R':
            s.key('R')
            s.key('R',False)
            original=s.p.substep
            force=[]
            def off():
                original()
                force.append(float(np.max(np.abs(s.p.d.actuator_force[:6]))))
            s.p.substep=off
            for _ in range(25):
                _,on=s.tick()
                assert not on and not s.driver.brake and not s.button.down
            assert len(force)==400 and max(force)==0.
            return dict(action=action,steps=len(force),off_peak_nm=max(force),phase=s.phase)
        s.key('W',False)
        s.tick()
        assert not s.driver.brake
        if action=='S':s.key('S')
        start=float(s.p.d.qpos[0])
        for _ in range(60):s.tick()
        dx=float(s.p.d.qpos[0]-start)
        return dict(action=action,dx=dx,guard=s.guard,phase=s.phase,trigger=abort,
                    hops=s.button.count,tilt=float(s.p.tilt()))

def main():
    v=Preview71()
    tests=[('tap_still',0,1),('tap_accel',36,1),('tap_cruise',150,1),
           ('release_W',150,1,1,6),('release_air',61,15),('hold_still',0,130,3),
           ('hold_moving',150,130,3),('double',61,33,2,33,'T')]
    with patch.object(h,'scene',lambda model,ticks,course='1':scene(v,course,ticks)):
        jumps=[h.jump(v.model,*item) for item in tests]
    wall=[test_wall(v,action) for action in ('R','S','release')]
    old=v.controller('F',31)
    entry=replay71.run(old)
    v.switch()
    assert v.controller('1',31).version=='preview7'
    control=replay71.run(v.controller('F',31))
    assert control['err']==0.
    return dict(jumps=jumps,wall=wall,entry=entry,control=control)

if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--tag',required=True)
    file=ROOT/f'results/audit71_{cli.parse_args().tag}.json'
    if file.exists():raise FileExistsError(file)
    results=main()
    with file.open('x') as f:json.dump(results,f,indent=2,allow_nan=False,default=float)
    print([(r['label'],r['ok'],r['fail']) for r in results['jumps']])
    print(results['wall'])
    print(results['entry'])
