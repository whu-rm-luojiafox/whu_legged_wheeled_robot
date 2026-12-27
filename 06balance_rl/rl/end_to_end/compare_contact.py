"""Simulation-only controls for separating step contact from an active jump.

Run with the MJLab interpreter and -B. No changes to the simulator controls or
firmware. No learned step skill is loaded. Every trial begins at the initial
keyframe, with the selected drive policy and shaft-speed dependent limits.
"""
import itertools
import json
import math
from collections import deque

import mujoco as mj
import numpy as np

from arena import Arena
from drive import Drive, ROOT, selected
from motor_limits import DEFAULT

EDGE = 5.4
SEEDS = (31, 701, 702, 703)
# (approach leg length, pull duration in ticks, request zero speed during pull)
MODES = {'drive': (.22, 0, False), 'tuck': (.22, 7, False),
         'mid_tuck': (.28, 9, False), 'raise_tuck': (.34, 7, True), 'raise_slow_tuck': (.34, 15, True)}


def smooth(a, b, fraction):
    f = min(1., max(0., fraction))
    return a + (b-a)*f*f*(3.-2.*f)


def trial(mode, height, speed, seed, mu=1.):
    high, pull, pause = MODES[mode]
    p = Arena(height, EDGE, mu, motors=DEFAULT)
    p.reset(seed=seed)
    policy = Drive(selected())
    dt = float(p.m.opt.timestep)
    assert abs(dt*16-.020) < 1e-8
    u, hit, first, preimpact_v = None, None, None, None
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
    for i in range(330):
        request = speed
        length = .22 if i < 30 else high
        if hit is not None:
            age = i-hit
            if pull:
                if age <= pull:
                    length = smooth(high, .17, age/pull)
                    if pause:
                        request = 0.
                else:
                    length = smooth(.17, .22, (age-pull)/25.)
                # The special skill owns the height slew, without touching physics.
                policy.height = length
            if age >= 30:
                request = 0.
        u = policy.step(p, (request, 0., length), u)
        p.d.ctrl[:6] = u
        for k in range(16):
            tick = 16*i+k
            incoming = float(p.d.qvel[0])
            p.substep()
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
        p.envelope.update()
        mj.mj_forward(p.m,p.d)
        if pmax > 70 or (hit is not None and i-hit >= 80):
            break
    body = normal['nonwheel_step'] + normal['nonwheel_floor'] > 0.
    return dict(mode=mode,height_m=height,speed_m_s=speed,seed=seed,friction=mu,
                first_contact=first,body_contact=body,approach_vx_m_s=preimpact_v,
                tire_face_s=step_tire,nonwheel_step_s=step_body,peak_tilt_deg=pmax,
                normal_impulse_Ns=normal,first50ms_Ns=first50,peak_contact_N=fmax,
                longest_both_s=longest*dt,final_both_s=strict*dt,
                top_once=cleared,tolerant=tolerant,best_fill=best_fill,
                climbed=longest*dt>=.30,clean=longest*dt>=.30 and not body and pmax<25.,
                final_x_m=float(p.d.qpos[0]),final_tilt_deg=float(p.tilt()))


def main():
    episodes, summary = [], []
    for h,v,key in itertools.product((.06,.10,.20), (2.,2.2), MODES):
        rows = [trial(key,h,v,s) for s in SEEDS]
        episodes.extend(rows)
        stats = dict(mode=key,height_m=h,speed_m_s=v,n=len(rows),
                     climbed=sum(t['climbed'] for t in rows),
                     clean=sum(t['clean'] for t in rows),
                     top_once=sum(t['top_once'] for t in rows),
                     tolerant=sum(t['tolerant'] for t in rows),
                     body_hits=sum(t['body_contact'] for t in rows),
                     max_tilt_deg=max(t['peak_tilt_deg'] for t in rows),
                     mean_first50ms_Ns={k:sum(t['first50ms_Ns'][k] for t in rows)/len(rows)
                                        for k in rows[0]['first50ms_Ns']})
        summary.append(stats)
        print(h,v,key,stats['top_once'],stats['tolerant'],stats['body_hits'],
              round(stats['max_tilt_deg'],1),flush=True)
    report = dict(policy=selected().relative_to(ROOT).as_posix(),edge_m=EDGE,conditions=MODES,
        notes=[
            'Only DRIVE is loaded, no jump command or policy. All approaches start with 22 cm requested.',
            'Drive holds 22 cm. Tuck retracts to 17 cm over 140 ms. Mid_tuck targets 28 cm, then retracts in 180 ms. Raise variants command 34 cm from 0.6 s, retract over 140 or 300 ms and request zero speed during retraction. Return to 22 cm takes 500 ms.',
            'Inspired by balance_04 chassis_climb.c pull and stand stages only. The original has different travel, 1.5 m/s approach limit and pitch detection. Not a reproduction.',
            'First loaded contact of any geom with step is an optimistic simulator trigger at the next policy tick. Height slew is skill-controlled during pull/stand. No state reset at contact.',
            'All request speed zero 600 ms after first impact. Stop measurement 1.6 s after impact or at 70 deg tilt. Includes settling after impact, not a final parking test.',
            'Climbed requires >=0.3 s uninterrupted both wheels >1 N on the top, tilt <10 deg and no other ground contact at each 1.25 ms substep. Clean also requires no nonwheel impacts and peak tilt <25 deg.',
            'top_once requires simultaneous loaded wheel-top contacts at one sample only. Tolerant requires a 300 ms window with at least 80% simultaneous loaded contacts, no dropout longer than 10 ms, tilt <10 deg and no nonwheel contacts throughout the window.',
            'wheel_face includes corner normals with abs(nx)>0.5. First50ms impulses sum positive contact normals in the first 50 ms per category, both wheels combined. Peak is per contact. Body contact means any nonwheel geom, including legs.',
            'Model forces and impulses are comparison proxies, not measured hardware damage. Four initial states, fixed friction 1.0.'],
        summary=summary,episodes=episodes)
    (ROOT/'results/contact_baseline.json').write_text(json.dumps(report,indent=2,allow_nan=False),encoding='utf8')


if __name__=='__main__':
    main()
