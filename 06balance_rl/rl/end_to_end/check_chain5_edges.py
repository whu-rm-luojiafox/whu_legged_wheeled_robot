"""End-to-end manual release/abort checks at the V5 dynamic handoff."""
import json
from drive import ROOT,R
from manual_v5 import ManualV5


def scene():
    s=ManualV5('T',31)
    for _ in range(65):s.tick()
    s.key('W')
    # Independent operator key cue. The controller never consumes this range.
    for _ in range(200):
        if -4.82-max(s.p.d.xpos[s.p.wheels,0])-R<=.56:break
        s.tick()
    s.key('7')
    return s


def test(mode):
    s=scene()
    for _ in range(20):
        assert not s.can_chain()
        s.tick()
    assert s.can_chain()
    if mode=='release':s.key('7',False)
    elif mode=='stop':s.key(' ')
    elif mode=='drive_release':s.key('W',False)
    elif mode=='power':s.key('R')
    elif mode=='steer':s.key('A')
    elif mode=='fault':s.support.fault=True
    elif mode=='no_load':s.support.landed=False
    elif mode=='no_air':s.support.airborne=False
    elif mode=='blocked':s.guard=True
    assert bool(s.can_chain())==(mode=='commit')
    s.tick()
    assert s.button.count==(0 if mode=='power' else 2 if mode=='commit' else 1)
    if mode=='commit':
        s.key('7',False)
        for _ in range(11):s.tick()
        s.key('W',False)
        for _ in range(160):s.tick()
        assert s.event=='BALANCED' and s.button.count==2 and not s.footing.impact
    if mode=='power':assert not s.chain_active and s.phase=='OFF'
    return dict(action=mode,mode=s.phase,event=s.event,count=s.button.count,ok=True)


if __name__=='__main__':
    cases='release stop drive_release power steer fault no_load no_air blocked commit'.split()
    rows=[test(m) for m in cases]
    print(rows)
    (ROOT/'results/chain5_edges.json').write_text(json.dumps(rows,indent=2))
