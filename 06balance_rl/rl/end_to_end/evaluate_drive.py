"""Independent, closed-loop native MuJoCo evaluation. Uses deployment ONNX."""
import argparse, json, math, time
import numpy as np
import mujoco as mj
from arena import Arena
from motor_limits import DEFAULT
from drive import Drive, ROOT, R

CASES = {'stay':(0.,0.,.22), 'forward':(2.,0.,.22), 'reverse':(-2.,0.,.22),
         'fast':(2.2,0.,.22),'fast_reverse':(-2.2,0.,.22),
         'turn':(0.,2.,.22), 'spin':(0.,8.,.22), 'spin_reverse':(0.,-8.,.22),
         'low':(2.,0.,.17),'high':(2.,0.,.34)}
NOISE = np.array([.012]*3+[.002]*3+[.001]*4+[.03,.10,.03]*2)


def episode(driver,case,stress,seed,samples=None):
    rng = np.random.default_rng(seed)
    p = Arena(friction=.73 if stress else 1.,motors=DEFAULT)
    if stress:
        p.m.actuator_biasprm[6:8,0] = 91 if seed%2 else 109
    p.reset(seed=seed)
    driver.clear()
    prev = None
    rows = []
    origin = p.d.qpos[:2].copy()
    v,w,h = CASES[case]
    for i in range(420):
        ref = (v,w,h) if 30<=i<260 else (0.,0.,.22)
        if stress and i==173:
            p.d.qvel[0] += .12
        u = driver.step(p,ref,prev,rng.standard_normal(16)*NOISE if stress else None)
        if samples is not None and i in (0,52,153,200,270,395):
            samples.append((driver.obs.copy(),u.copy()))
        if stress and i:
            for j in range(16):
                p.d.ctrl[:6] = prev if j<4 else u
                p.substep()
            mj.mj_forward(p.m,p.d)
        else:
            p.advance(u)
        prev = u
        x = p.d.xmat[p.base]
        speed = p.d.qvel[:2]@x[[0,3]]/max(np.hypot(x[0],x[3]),1e-6)
        tilt = math.degrees(math.acos(np.clip(x[8],-1,1)))
        rows.append([speed,p.d.qvel[5],tilt,p.other_contact(),np.mean(p.d.ten_length[:2]),*p.d.qpos[:2]])
        if tilt>48 or not np.isfinite(rows[-1]).all():
            break
    a = np.array(rows)
    ok = len(a)==420 and not a[:,3].any() and a[:,2].max()<25
    result = dict(case=case,stress=stress,seed=seed,steps=len(a),ok=bool(ok),
                  max_tilt_deg=float(a[:,2].max()),body_touch=bool(a[:,3].any()))
    if len(a)==420:
        x,y,_,_,z = a[190:260,:5].T
        xy = a[190:260,5:]
        result.update(orbit_r=np.linalg.norm(xy-xy.mean(0),axis=1).mean(),
                      end_offset=np.linalg.norm(a[-1,5:]-origin),peak_v=np.max(abs(a[:,0])))
        result.update(speed=x.mean(),yaw=y.mean(),v_mae=np.mean(abs(x-v)),w_mae=np.mean(abs(y-w)),
                      length_mae=np.mean(abs(z-h)),stop_v=np.mean(abs(a[-25:,0])),stop_w=np.mean(abs(a[-25:,1])))
    return result


def evaluate(path,seeds):
    d = Drive(path)
    start = time.perf_counter()
    records = [episode(d,c,s,seed) for s in (False,True) for c in CASES for seed in seeds]
    report = dict(path=path.relative_to(ROOT).as_posix(),seconds=time.perf_counter()-start,episodes=records)
    for stress in (False,True):
        group = [r for r in records if r['stress']==stress]
        mean = lambda key: round(float(np.mean([r[key] for r in group if key in r])),5)
        motion = [r for r in group if CASES[r['case']][0] and 'v_mae' in r]
        rot = [r for r in group if CASES[r['case']][1] and 'w_mae' in r]
        report['stress' if stress else 'nominal'] = dict(total=len(group),passed=sum(r['ok'] for r in group),
            drive_mae=round(float(np.mean([r['v_mae'] for r in motion])),5),
            turn_mae=round(float(np.mean([r['w_mae'] for r in rot])),5),
            **{k:mean(k) for k in ['v_mae','w_mae','stop_v','stop_w','length_mae']})
    print(report['path'], report['nominal'],report['stress'],flush=True)
    dest = ROOT/'results'/'drive'/('_'.join(path.relative_to(ROOT/'runs').with_suffix('').parts)+'.json')
    dest.write_text(json.dumps(report,indent=2,allow_nan=False))
    return report

if __name__ == '__main__':
    a = argparse.ArgumentParser()
    a.add_argument('paths',nargs='+',help='relative to runs/')
    a.add_argument('--seeds',type=int,nargs='+',default=[701,702,703])
    args = a.parse_args()
    for name in args.paths:
        evaluate(ROOT/'runs'/name,args.seeds)
