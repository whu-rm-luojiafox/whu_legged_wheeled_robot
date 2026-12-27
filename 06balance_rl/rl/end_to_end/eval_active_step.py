"""Compare manual 7 + active step ONNX with compare_contact.py at substep resolution.

Example from the project root:
python -B rl/end_to_end/eval_active_step.py runs/step02/step_40.onnx results/active_40.json
"""
import argparse
from collections import deque
import hashlib
import itertools
import json
import math
from pathlib import Path
import statistics
import mujoco as mj
import numpy as np

from compare_contact import EDGE, SEEDS
from drive import ROOT, selected
from live_control import Live


def trial(course, speed, seed, step_path, mu=1.):
    s = Live(course, seed=seed, friction=mu, step_path=step_path)
    p = s.p
    height = p.height
    assert abs(p.edge-EDGE)<1e-6
    dt = float(p.m.opt.timestep)
    assert abs(dt*16-.020) < 1e-8
    hit, first, preimpact_v = None, None, None
    pmax = strict = longest = 0
    on_plate = False
    loaded, best_fill, gap, tolerant = deque(), 0., 0, False
    width = round(.3/dt)
    allowed = round(.01/dt)
    exposed, cleared = 0, False
    step_tire, step_body = None, None
    force = np.zeros(6)
    normal = {'wheel_face': 0., 'nonwheel_step': 0., 'nonwheel_floor': 0.}
    first50 = {k: 0. for k in normal}
    starts = {}
    fmax = {k: 0. for k in normal}
    tires = {int(g): 1 << i for i, g in enumerate(p.wheel_geoms)}
    tilt_ok = math.cos(math.radians(10.))
    substep = p.substep
    tick = -1
    touchdown = strict_at = tolerant_at = None
    arm_s = release_s = None

    def observe():
        # Measure the same force, orientation and continuity tests as compare_contact.
        nonlocal tick, hit, first, preimpact_v, step_tire, step_body
        nonlocal pmax, strict, longest, gap, exposed, best_fill, tolerant, cleared
        nonlocal touchdown, strict_at, tolerant_at
        tick += 1
        incoming = float(p.d.qvel[0])
        substep()
        top = 0
        body_touch = False
        for index, c in enumerate(p.d.contact):
            a, b = c.geom
            if b == p.step_id or b == p.floor_id:
                a, b = b, a
            if a not in (p.floor_id,p.step_id) or c.dist > 0:
                continue
            if a == p.floor_id and b in tires:
                continue
            mj.mj_contactForce(p.m,p.d,index,force)
            fn = max(0., float(force[0]))
            if fn <= 0.:
                continue
            if a == p.step_id and hit is None:
                hit = i
                first = 'tire' if b in tires else p.m.body(p.m.geom_bodyid[b]).name
                preimpact_v = incoming
            if b in tires:
                if abs(c.frame[2]) > .8 and c.pos[2] >= height-.002 and fn > 1.:
                    top |= tires[b]
                    if touchdown is None:
                        touchdown = tick
                if abs(c.frame[0]) <= .5:
                    continue
                key = 'wheel_face'
                if step_tire is None:
                    step_tire = tick*dt
            else:
                body_touch = True
                key = 'nonwheel_step' if a == p.step_id else 'nonwheel_floor'
                if a == p.step_id and step_body is None:
                    step_body = tick*dt
            start = starts.setdefault(key,tick)
            if (tick-start)*dt < .050:
                first50[key] += fn*dt
            normal[key] += fn*dt
            fmax[key] = max(fmax[key], fn)
        up = float(p.d.xmat[p.base,8])
        pmax = max(pmax, math.degrees(math.acos(max(-1.,min(up,1.)))))
        on_plate = top == 3 and not body_touch and up > tilt_ok
        strict = strict+1 if on_plate else 0
        longest = max(longest,strict)
        # 10 ms maximum dropout AND at least 80% loaded in a 300 ms window.
        # No gaps whatsoever allowed in tilt or nonwheel-contact conditions.
        gap = 0 if on_plate else gap+1
        if gap > allowed or body_touch or up <= tilt_ok:
            loaded.clear()
            exposed = 0
        else:
            loaded.append(int(on_plate))
            exposed += int(on_plate)
            if len(loaded)>width:
                exposed -= loaded.popleft()
            if len(loaded)==width:
                best_fill = max(best_fill, exposed/width)
                tolerant |= exposed>=.80*width
        if top == 3:
            cleared = True
        if tolerant and tolerant_at is None:
            tolerant_at = tick
        if strict >= width and strict_at is None:
            strict_at = tick
    p.substep = observe
    s.key('W')
    if speed>2.:
        s.key('SHIFT')
    try:
        for i in range(330):
            if arm_s is None and s.ready:
                arm_s = p.d.time
                s.key('7')
                s.key('7',False)
            if touchdown is not None and i-touchdown//16==30:
                s.key('W',False)
                release_s = p.d.time
            s.tick()
            assert tick+1 == (i+1)*16
            if pmax > 70 or (hit is not None and i-hit>=80):
                break
    finally:
        p.substep = substep
    body = normal['nonwheel_step'] + normal['nonwheel_floor'] > 0.
    def since_landing(t):
        return None if touchdown is None or t is None else (t+1-touchdown)*dt
    return dict(mode='active',course=course,
                arm_s=arm_s,launch_s=s.jump_time,arm_gap_m=s.key_gap,launch_gap_m=s.last_gap,
                release_s=release_s,first_wheel_top_s=None if touchdown is None else touchdown*dt,
                strict_confirmation_s=since_landing(strict_at),tolerant_confirmation_s=since_landing(tolerant_at),
                peak_rise_m=float(s.peak),last_event=s.event,height_m=height,speed_m_s=speed,seed=seed,friction=mu,
                first_contact=first,body_contact=body,approach_vx_m_s=preimpact_v,
                tire_face_s=step_tire,nonwheel_step_s=step_body,peak_tilt_deg=pmax,
                normal_impulse_Ns=normal,first50ms_Ns=first50,peak_contact_N=fmax,
                longest_both_s=longest*dt,final_both_s=strict*dt,
                top_once=cleared,tolerant=tolerant,best_fill=best_fill,
                climbed=longest*dt>=.30,clean=longest*dt>=.30 and not body and pmax<25.,
                final_x_m=float(p.d.qpos[0]),final_tilt_deg=float(p.tilt()))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('model',type=Path,nargs='?',default=Path('runs/step02/step_40.onnx'))
    parser.add_argument('output',type=Path,nargs='?',default=Path('results/active_40.json'))
    args = parser.parse_args()
    path = ROOT/args.model
    output = ROOT/args.output
    if not path.is_file() or output.suffix != '.json':
        parser.error('Specify an existing step ONNX and a JSON report path')
    episodes, summary = [], []
    for course,v in itertools.product(('0','8','9'), (2.,2.2)):
        rows = [trial(course,v,seed,path) for seed in SEEDS]
        episodes.extend(rows)
        times = [r['tolerant_confirmation_s'] for r in rows if r['tolerant_confirmation_s'] is not None]
        stats = dict(mode='active',height_m=rows[0]['height_m'],speed_m_s=v,n=len(rows),
                     climbed=sum(t['climbed'] for t in rows),clean=sum(t['clean'] for t in rows),
                     top_once=sum(t['top_once'] for t in rows),tolerant=sum(t['tolerant'] for t in rows),
                     body_hits=sum(t['body_contact'] for t in rows),
                     wheel_face_hits=sum(t['tire_face_s'] is not None for t in rows),
                     max_tilt_deg=max(t['peak_tilt_deg'] for t in rows),
                     median_tolerant_confirmation_s=statistics.median(times) if times else None,
                     mean_first50ms_Ns={k:sum(t['first50ms_Ns'][k] for t in rows)/len(rows)
                                        for k in rows[0]['first50ms_Ns']})
        summary.append(stats)
        print(stats,flush=True)
    report = dict(policy=selected().relative_to(ROOT).as_posix(),step_policy=str(args.model),
        sha256=hashlib.sha256(path.read_bytes()).hexdigest(),edge_m=EDGE,
        notes=[
            'Live keyboard simulation, W and optional Shift. Press 7 once on first ready cue. Release W 30 control ticks after the tick containing the first loaded tire on the upper surface. No state reset.',
            'Observe through 80 control ticks after first loaded step contact or until tilt exceeds 70 deg. The reporting horizon and metrics match compare_contact.py. Active key release uses tire-top contact instead of the contact baseline first impact.',
            'Strict climbed: 300 ms consecutive substeps of simultaneous wheel loads >1 N on top with tilt <10 deg and no nonwheel contact. Clean additionally requires no nonwheel contact in the entire rollout and max tilt <25 deg.',
            'Tolerant: >=80% qualifying contact within 300 ms, max gap 10 ms, no gap in tilt or nonwheel criteria. Confirmation latency starts at first loaded tire top and includes the 300 ms observation window.',
            'wheel_face includes corners with abs(nx)>0.5. First50ms_Ns integrates positive normal force per category. Body includes legs. Results are simulation, not hardware damage estimates.'],
        summary=summary,episodes=episodes)
    output.write_text(json.dumps(report,indent=2,allow_nan=False),encoding='utf8')


if __name__=='__main__':
    main()
