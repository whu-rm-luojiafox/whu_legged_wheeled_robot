"""V5 integration and protection tests on the live keyboard controller."""
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from unittest.mock import patch
import json, sys
import numpy as np
from drive import ROOT
from manual_v5 import ManualV5
from check_chain5 import run
from check_manual_routes import cases,extra_cases

def protection():
    for tilt in (18.,60.):
        s=ManualV5('1')
        for _ in range(100):s.tick()
        advance=s.p.advance
        def tilted(*args):
            # Inject an IMU tilt at the guard input, not a real fall.
            advance(*args)
            s.p.d.xmat[s.p.base,8]=np.cos(np.deg2rad(tilt))
        with patch.object(s.p,'advance',tilted):
            for _ in range(7):s.tick()
            assert not s.guard
            s.tick()
        assert s.guard and bool(s.severe)==(tilt==60.)
        for key in ('W','7','A'):s.key(key)
        assert not s.op.held and not s.button.down
        for _ in range(24):s.tick()
        assert s.guard
        for _ in range(80):s.tick()
        assert s.guard==(tilt==60.) and not s.op.held and not s.button.down
        if tilt==18.:
            s.key('W')
            for _ in range(250):s.tick()
            assert not s.drop_count and s.op.speed>1.9 and not s.guard
            s.drop_index=0
            s.key('7')
            assert not s.button.down
            s.tick()
            assert s.drop_index==1
        s.key('R')
        _,enabled=s.tick()
        assert not enabled and s.phase=='OFF' and not s.op.held and s.drop_index<0
        assert np.max(np.abs(s.p.d.actuator_force[:6]))<1e-8
    print('PASS protection, rearming, straight drive, descent interruption, zero drive torque',flush=True)

def routes():
    jobs=[(c,i,38618,'manual_v5:ManualV5') for sample,n in ((cases(True),4),(extra_cases(),3))
          for c in sample for i in range(n)]
    with ProcessPoolExecutor(3) as pool:
        rows=list(pool.map(run,jobs))
    summary={}
    for name in dict.fromkeys(r['label'] for r in rows):
        g=[r for r in rows if r['label']==name]
        summary[name]=dict(passed=sum(r['ok'] for r in g),total=len(g),
            body=sum(r['body'] for r in g),issues=dict(Counter(k for r in g for k in r['fail'])))
        print(name,summary[name])
    report=dict(summary=summary,rows=rows,passed=sum(r['ok'] for r in rows),total=len(rows),
                body=sum(r['body'] for r in rows))
    print(report['passed'],'/',report['total'],'non-wheel contacts',report['body'])
    (ROOT/'results/routes5.json').write_text(json.dumps(report,indent=2,allow_nan=False))

if __name__=='__main__':
    if '--routes' in sys.argv:routes()
    else:protection()
