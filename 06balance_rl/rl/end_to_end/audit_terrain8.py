"""Verify the exact preview model, manual jumps and power-off, separately from curb scoring."""
import argparse
import json
from unittest.mock import patch
from explore_terrain8 import TerrainPreview, PATH
from drive import ROOT
from audit7 import test,scene
import check_handoff6 as h

def check():
    v=TerrainPreview()
    assert v.model==PATH
    v.switch()
    assert v.model==v.old and v.controller('=',31).version=='preview71'
    v.switch()
    assert v.controller('=',31).version=='experimental8b20'
    with patch.object(h,'scene',lambda model,ticks,course='1':scene(v,course,ticks)):
        jumps=[h.jump(v.model,*c) for c in (
            ('tap_still',0,1),('tap_accel',36,1),('tap_cruise',150,1),
            ('release_W',150,1,1,6),('release_air',61,15),('hold_still',0,130,3),
            ('hold_moving',150,130,3),('double',61,33,2,33,'T'))]
    stops=[test(v.controller('1',6203),.34,46,99,off) for off in (1,6,14,21,30,45)]
    print([(r['label'],r['ok'],r['fail']) for r in jumps])
    return dict(model=str(PATH.relative_to(ROOT)),jumps=jumps,stops=stops)

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--tag',required=True)
    out=ROOT/f'results/audit_terrain8_{p.parse_args().tag}.json'
    if out.exists():raise FileExistsError(out)
    report=check()
    with out.open('x') as f:json.dump(report,f,indent=2,default=float,allow_nan=False)
