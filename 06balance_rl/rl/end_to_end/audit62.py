"""Read-only consistency audit for the released simulation pair and test reports."""
import hashlib,json,tempfile
from pathlib import Path
from collections import Counter
import numpy as np
from drive import ROOT
from explore62 import Preview62,Trace62
from rearm62 import parameters,side_parameters
from land_features62 import WIDTH
from check_transition62 import setup,cases

def read(name):
    return json.loads((ROOT/name).read_text(encoding='utf-8'))

def check():
    m=read('rl/drive62.json')
    p=Preview62()
    assert p.model==ROOT/m['path'] and p.reference==ROOT/read('rl/drive61.json')['path']
    assert m['drive_parent']==hashlib.sha256(p.reference.read_bytes()).hexdigest()
    for path in m['tests']:
        r=read(path)
        if path.endswith('comparison.json'):
            assert r['sha256']==m['recovery_sha256'] and r['host_c_vs_ort_max_abs']<2e-5
        else:
            assert r['sha256']==m['sha256'],path
    parameters()
    side_parameters()
    with tempfile.TemporaryDirectory() as folder:
        trace=Trace62(Path(folder))
        c=next(c for c in cases() if c['scene']=='down16')
        s=setup(c,p.model)
        meta=s.driver.rough.get_modelmeta().custom_metadata_map
        assert meta['recovery_path']==m['jump_residual'] and meta['recovery_sha256']==m['recovery_sha256']
        assert s.driver.limit_drop and s.driver.split_absorb
        for k in range(-c['drive_ticks']-c['idle_ticks'],128):
            key={-c['drive_ticks']:('W',True),0:('7',True),2:('7',False)}.get(k)
            if key:
                s.key(*key)
                trace.key(*key)
            s.tick()
            trace.frame(s)
        trace.flush()
        rows=json.loads((Path(folder)/'last_jump.json').read_text())
        assert any(r['landing62']['late'] for r in rows)
        assert s.driver.land_count==1 and s.driver.land_obs.shape==(WIDTH,)
        assert s.phase=='DRIVE' and not s.guard
    p.switch()
    ref=p.controller('1',31)
    assert not hasattr(ref.driver,'landing_correction') and not hasattr(ref.driver,'rearm')
    base=read('results/holdout62_v61.json')
    trial=read('results/holdout62_v62final.json')
    assert len(base['rows'])==len(trial['rows'])==72
    changes=Counter()
    for a,b in zip(base['rows'],trial['rows']):
        assert all(a[k]==b[k] for k in ('seed','route','drive_ticks','boost','edge_m','scene','height_cm',
            'bank_deg','yaw_deg','mu','gas_n','idle_ticks','release_tick'))
        changes[a['ok'],b['ok']]+=1
    print('Paired holdout (V6.1, V6.2)',dict(changes))
    timing=trial['timing']
    print('T failures by actual number of starts',Counter(len(r['starts']) for r in timing if not r['ok']))
    assert read('results/drive6_t61final_full.json')['rows']==read('results/drive6_v62final_full.json')['rows']
    blind=read('results/blind6_v62final.json')
    assert all(not r.get('max_abs_cmd_error') for r in blind['rows'])
    print('PASS V6.2 package, 10 reports, telemetry, V6.1 switch, drive parity and blind prefix')

if __name__=='__main__':check()
