"""Native V9 telemetry regression. Uses no hardware or training processes."""
import argparse
from datetime import datetime
import hashlib
import json
from pathlib import Path
import tempfile

import numpy as np

import climb9
import recover9
from check_drive6 import Score
from drive import ROOT
from explore7 import Preview7
from trace9 import Trace9, attach


class Preview(Preview7):
    steps={**Preview7.steps,'=':.05}


def test(view,folder,course,steps,inputs,*,climb=False,short=False,recover=False):
    plain,logged=(view.controller(course,31) for _ in range(2))
    if recover:
        for s in (plain,logged):recover9.attach(s)
    if climb:
        for s in (plain,logged):climb9.attach(s)
    if short:
        for s in (plain,logged):s.op.length=.19
    monitor=logged.p.monitor=Score(logged.p,'up10')
    assert attach(logged) is logged and attach(logged) is logged
    trace=Trace9(folder)
    loaded=impulse=peak=off_peak=0.
    disabled=onsets=missed=0
    markers=[]
    pairs=set()
    states=set()
    recovery_states=set()
    for tick in range(steps):
        for edge in inputs.get(tick,()):
            key,down=edge[1:],edge[0]=='+'
            trace.key(key,down)
            for s in (plain,logged):s.key(key,down)
        # R clears the legacy monitor. Reinstall the independent oracle only;
        # the V9 sampler remains in the normal Footing path throughout.
        logged.p.monitor=monitor
        plain.tick()
        logged.tick()
        trace.frame(logged)
        assert not trace.warning,trace.warning
        assert plain.phase==logged.phase and plain.guard==logged.guard
        for attr in ('qpos','qvel','ctrl','actuator_force'):
            assert np.array_equal(getattr(plain.p.d,attr),getattr(logged.p.d,attr)),(tick,attr)
        row=trace.rows[-1]
        v=row['v9']
        assert v['steps']==16
        assert row['keys']==list(inputs.get(tick,()))
        if not v['enabled']:
            off_peak=max(off_peak,v['motor_peak_nm'])
            disabled+=1
        states.add(v['climb']['state'])
        recovery_states.add(v['recovery']['state'])
        markers.extend(v['markers'])
        onsets+=logged.trace9.onset
        if v['contacts'] and not row['actual_contact']:missed+=1
        points=np.zeros(16)
        for pair in v['contacts']:
            pairs.add((pair['geom'],pair['surface']))
            forces=np.array(pair['normal_n'])
            assert len(forces)==16
            assert abs(forces.sum()*v['dt_s']-pair['impulse_ns'])<1e-8
            assert abs((forces>0).sum()*1000*v['dt_s']-pair['duration_ms'])<1e-9
            points+=forces
            peak=max(peak,pair['peak_n'])
        assert abs((points>0).sum()*1000*v['dt_s']-v['duration_ms'])<1e-9
        loaded+=v['duration_ms']
        impulse+=v['impulse_ns']
        if not logged.p.field:
            assert abs(loaded-monitor.n*1000*monitor.dt)<1e-8
            assert abs(impulse-monitor.impulse)<1e-8
            assert abs(peak-monitor.peak)<1e-8
    assert off_peak==0.0
    assert not trace.warning
    before=set(Path(folder).glob(f'{trace.session}_*.json'))
    trace.flush()
    assert not trace.warning
    files=sorted(Path(folder).glob(f'{trace.session}_*.json'))
    assert len(files)==len(markers)
    assert not list(Path(folder).glob('last_*.json'))
    for marker,file in zip(markers,files):
        assert file.stem==f'{trace.session}_{marker}'
        rows=json.loads(file.read_bytes())
        assert rows and all('plant_state' in r and 'landing62' in r and 'v7' in r for r in rows)
        assert sum(marker in r['v9']['markers'] for r in rows)==1
        assert all(a['t']<b['t'] for a,b in zip(rows,rows[1:]))
    return dict(course=course,frames=steps,substeps=16*steps,disabled=disabled,off_peak_nm=off_peak,
                files=len(files),autoflush=len(before),events=markers,
                states=sorted(v for v in states if v),contact_bursts=onsets,
                recovery=sorted(r for r in recovery_states if r),
                pairs=sorted(pairs),contact_ms=loaded,impulse_ns=impulse,peak_n=peak,
                frames_with_impact_but_no_last_substep_contact=missed,
                identical_to_uninstrumented=True)


def run(folder):
    v=Preview()
    with tempfile.TemporaryDirectory(dir=folder) as tmp:
        coast=test(v,tmp,'L',235,{50:['+W']},short=True)
        assert coast['frames_with_impact_but_no_last_substep_contact']>0
        manual=test(v,tmp,'1',260,{24:['+F','-F'],28:['+D'],29:['-D'],
            30:['+F','-F'],60:['+7','-7'],104:['+R','-R'],106:['+F','-F']},climb=True)
        assert manual['disabled']>0 and manual['autoflush']>=2
        assert {'armed','cancelled','rejected'}<=set(manual['states'])
        assert sum(m.endswith('_F') for m in manual['events'])==3
        field=test(v,tmp,'T',225,{50:['+W']})
        assert any(surface.startswith('uc_') for _,surface in field['pairs'])
        assert any(m.endswith('_guard') for m in field['events'])
        high=test(v,tmp,'9',521,{100:['+F','-F'],250:['+W']},climb=True)
        assert 'active' in high['states'] and any(s=='step' for _,s in high['pairs'])
        fallen=test(v,tmp,'2',65,{})
        assert fallen['disabled']==65 and any(s=='floor' for _,s in fallen['pairs'])
        blocked=test(v,tmp,'=',495,{125:['+W']},climb=True,recover=True)
        assert {'LOCKED','UNLOAD','SETTLE','IDLE'}<=set(blocked['recovery'])
        assert any(m.endswith('_guard_cleared') for m in blocked['events'])
        return dict(controller='Preview7, optional climb9 and recover9, original 20 ms control period',
                    climb_sha256=hashlib.sha256(climb9.FILE.read_bytes()).hexdigest(),
                    tests=[coast,manual,field,high,fallen,blocked])


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--tag',default=datetime.now().strftime('%Y%m%d_%H%M%S'))
    tag=parser.parse_args().tag
    if not tag or not all(x.isalnum() or x=='_' for x in tag):parser.error('invalid tag')
    folder=ROOT/'results/trace9_test'
    folder.mkdir(parents=True,exist_ok=True)
    results=run(folder)
    with (folder/f'{tag}.json').open('x',encoding='utf-8') as f:
        json.dump(results,f,indent=2,allow_nan=False)
    print('PASS',sum(r['substeps'] for r in results['tests']),'physical steps,',
          sum(r['files'] for r in results['tests']),'unique windows')
