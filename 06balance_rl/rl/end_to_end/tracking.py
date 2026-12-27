"""Evaluate flat-ground balance and leg-length tracking with the viewer's key handler."""
import argparse
import json
import math
import statistics

import mujoco as mj
import numpy as np
import onnxruntime as ort

from evaluate import HERE, Plant, Operator, trial

OUTPUT = HERE / 'run'


def session(path):
    options = ort.SessionOptions()
    options.intra_op_num_threads = 1
    return ort.InferenceSession(str(path), options, providers=['CPUExecutionProvider'])


def change_height(policy, seed):
    rng = np.random.default_rng(seed)
    plant = Plant(gas_springs=True)
    pitch = rng.uniform(-.045, .045)
    plant.d.qpos[3:7] = [math.cos(pitch/2), 0, math.sin(pitch/2), 0]
    plant.d.qvel[4] = rng.uniform(-.15,.15)
    mj.mj_forward(plant.m, plant.d)
    op = Operator(plant, policy)
    # Each command stays active after the height or speed ramp has finished.
    stages = [('stand',.25,False),('drive',.25,True),('raise',.30,True),
              ('high',.34,True),('lower',.17,True),('nominal',.25,True),('stop',.25,False)]
    result = dict(seed=seed, stages={}, passed=True)
    for label, height, driving in stages:
        if driving and 'W' not in op.held:
            op.press('W')
        if not driving:
            op.release('W')
        if label=='nominal':
            op.press('Z')
        else:
            for _ in range(round(abs(height-op.length)*100)):
                op.press('X' if height>op.length else 'C')
        count = int(rng.integers(245,295))
        rows = []
        fell = False
        for _ in range(count):
            plant.advance(*op.tick())
            up=float(plant.d.xmat[plant.base,8])
            tilt=math.degrees(math.acos(np.clip(up,-1,1)))
            left,right=plant.d.ten_length[:2]
            # World X is the commanded direction. Include sideways drift in velocity error.
            vel_error=float(np.linalg.norm(plant.d.qvel[:2]-[.52 if driving else 0.,0.]))
            rows.append([left,right,max(abs(left-height),abs(right-height)),abs(left-right),
                         vel_error,tilt])
            if plant.other_contact() or up<.75:
                fell=True
                break
        arr=np.array(rows)
        l,r,err,delta,vel,tilt=arr[-50:].mean(0)
        peak=arr[:,5].max()
        ok=not fell and err<=.025 and delta<=.02 and vel<(.15 if driving else .09) and tilt<3 and peak<=12
        result['stages'][label]=dict(target_cm=height*100,left_cm=round(l*100,2),
            right_cm=round(r*100,2),length_error_cm=round(err*100,2),asymmetry_cm=round(delta*100,2),
            velocity_error_mps=round(vel,3),peak_deg=round(peak,2),tail_deg=round(tilt,2),
            ticks=len(rows),completed=not fell,passed=bool(ok))
        result['passed'] = result['passed'] and bool(ok)
        if fell:
            break
    return result


def inspect(path,seeds):
    sess=session(path)
    return dict(model=path.name,flat=[trial(sess,h,s) for h in (.25,.30,.34) for s in seeds],
                height_changes=[change_height(sess,s) for s in seeds])


def rank(data):
    rows=data['flat']
    changes=data['height_changes']
    trials=sum(row['passed'] for row in rows+changes)
    complete=sum('stop' in row['stages'] and row['stages']['stop']['ticks']==200
                 and not row['contact_at_end'] for row in rows)
    complete+=sum('stop' in row['stages'] and row['stages']['stop']['completed'] for row in changes)
    stages=0
    costs=[]
    for row in rows:
        for key,stage in row['stages'].items():
            vlim=.09 if key in ('settle','stop') else .15
            ratios=[stage['tail_v_error']/vlim,stage['tail_length_error_m']/.025,
                    stage['tail_tilt_deg']/3,stage['tilt_deg']/12]
            stages+=int(max(ratios)<=1)
            costs.append(max(ratios))
    for row in changes:
        for key,stage in row['stages'].items():
            stages+=int(stage['passed'])
            costs.append(max(stage['length_error_cm']/2.5,stage['velocity_error_mps']/
                             (.09 if key in ('stand','stop') else .15),stage['peak_deg']/12))
    return (complete,trials,stages,-statistics.mean(costs))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--final',action='store_true')
    args=parser.parse_args()
    cache=OUTPUT/'tracking_selection.json'
    history=json.loads(cache.read_text()) if cache.exists() else {}
    for path in sorted(OUTPUT.glob('policy_*.onnx')):
        epoch=int(path.stem.split('_')[1])
        if epoch<1000 or path.name in history:
            continue
        result=inspect(path,[69])
        history[path.name]=result
        tmp=cache.with_suffix('.tmp')
        tmp.write_text(json.dumps(history,indent=2))
        tmp.replace(cache)
        print(path.name,rank(result),flush=True)
    available=[name for name in history if (OUTPUT/name).is_file()]
    best=max(available,key=lambda name:rank(history[name]))
    print('Selected:',best,flush=True)
    if args.final:
        finalists=sorted(available,key=lambda name:rank(history[name]),reverse=True)[:4]
        confirm={}
        for name in finalists:
            second=inspect(OUTPUT/name,[403])
            confirm[name]={key:history[name][key]+second[key] for key in ('flat','height_changes')}
        best=max(finalists,key=lambda name:rank(confirm[name]))
        latest=max(history,key=lambda name:int(name[7:-5]))
        report=OUTPUT/'tracking_holdout.json'
        previous=json.loads(report.read_text())['models'] if report.exists() else {}
        details={}
        for name in dict.fromkeys(['policy_1000.onnx',latest,best]):
            if (OUTPUT/name).exists():
                details[name]=inspect(OUTPUT/name,[174,613,933])
            elif name in previous:
                details[name]=previous[name]
        scores={name:rank(confirm[name]) for name in finalists}
        (OUTPUT/'tracking_holdout.json').write_text(json.dumps(dict(selected=best,selection_seeds=[69,403],
            holdout_seeds=[174,613,933],finalist_scores=scores,models=details),indent=2))
        (OUTPUT/'tracking_candidate.txt').write_text(best+'\n',encoding='ascii')
        print('Independent tests complete:',best,flush=True)


if __name__=='__main__':
    main()
