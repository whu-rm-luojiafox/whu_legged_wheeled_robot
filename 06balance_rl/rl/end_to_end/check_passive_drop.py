"""Reproduce passive chassis rebounds in native MuJoCo.

Run check_passive_drop.py from this directory. All geometry and contact variants
are local to the experiment. No XML, policy or hardware parameters are written.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
from contextlib import ExitStack
from functools import partial
import json
from pathlib import Path
from unittest.mock import patch

import mujoco as mj
import numpy as np

from arena import Arena
import chassis
from live_control import Live
from motor_limits import DEFAULT
from rmuc2027 import field

RESULTS = Path(__file__).resolve().parents[2] / 'results'
SEED = 31
# (low, high, preserve original tire contact law)
CONTACTS = {'hard': (.98, .999, False), 'body70': (.70, .80, True),
            'body50': (.50, .70, True), 'all70': (.70, .80, False),
            'all50': (.50, .70, False)}
# Fall from the keyframe plus 24 cm with forward velocity and matching wheel
# spin. Include a vertical face, unboxed hfield, lane boundary and centre seam.
IMPACTS = [
    ('lane', -10., -2.1, 0., 0.),
    ('side', -10., -2.1, 0., 1.57),
    ('front', -10., -2.1, 1.57, 0.),
    ('back', -10., -2.1, -1.57, 0.),
    ('inverted', -10., -2.1, 3.14, 0.),
    ('face', -4.65, -2.15, 0., 1.57),
    ('crown', -2.30, 0., 1.57, 0.),
    ('side_seam', -4.40, -.58, -1.57, 0.),
    ('slope', -7., -.40, 0., 1.57),
    ('central', -5.25, 0., 0., 0.),
    ('grid', -9.4, -1.04, 0., 0.),
    ('grid_front', -9.4, -1.04, 1.57, 0.),
    ('entry', -6.30, -.52, 0., 0.)]


def contact_model(p, variant):
    """Override only a private compiled model, never the driving application."""
    if not p.field or variant == 'installed':
        return
    lo, hi, tire = CONTACTS[variant]
    g = p.floor_id
    p.m.geom_priority[g] = int(variant != 'hard')
    p.m.geom_priority[p.wheel_geoms] = 2 if tire else 0
    p.m.geom_solimp[g, :3] = [lo, hi, .0005]
    p.m.geom_solref[g] = [.004, 1.]


def trace(p, duration, samples=None):
    """Sample each integration step before the position update (not just 50 Hz)."""
    m, d = p.m, p.d
    m.opt.enableflags |= int(mj.mjtEnableBit.mjENBL_ENERGY)
    m.actuator_gainprm[:6] = 0.
    m.actuator_biasprm[:6] = 0.
    d.ctrl[:6] = 0.
    dt = m.opt.timestep
    n = round(duration / dt)
    data = np.zeros((n, 12))
    when_body = None
    worst = {}
    previous = None
    largest = -np.inf
    surfaces = getattr(p, 'surfaces', {p.step_id, p.floor_id})
    t0 = float(d.time)
    for i in range(n):
        # The current step's velocities have already been integrated when
        # mj_step returns. mj_subtreeVel still uses pre-integration cvel.
        pre_velocity = d.qvel.copy()
        p.substep()
        mj.mj_subtreeVel(m, d)
        # Constant extension forces have conservative potential -F*l.
        gas_work = d.actuator_force[6:] @ d.actuator_length[6:]
        e = d.energy.sum() - gas_work
        v = d.subtree_linvel[p.base]
        z = d.subtree_com[p.base, 2]
        penetration = -min(d.contact.dist, default=0.)
        power_error = d.qfrc_actuator @ pre_velocity - d.actuator_force[6:] @ d.actuator_velocity[6:]
        data[i] = (z, v[2], np.linalg.norm(v), e, penetration, d.ncon,
                   np.max(np.abs(d.actuator_force[:6])), gas_work, d.energy[1],
                   abs(power_error), d.subtree_com[p.base, 0], d.subtree_com[p.base, 1])
        if when_body is None and p.other_contact():
            when_body = i * dt
        if previous is not None and e - previous > largest:
            largest = e - previous
            worst = dict(time_s=i * dt, delta_j=largest, contact=last_contact)
        # Attribute a change in pre-step mechanical energy to the preceding
        # step's contact. A soft contact can return some stored energy.
        if d.ncon:
            c = d.contact[np.argmin(d.contact.dist)]
            last_contact = dict(n=d.ncon, penetration_mm=penetration * 1e3,
                                geom=[m.geom(int(g)).name for g in c.geom],
                                xyz=c.pos.tolist(), normal=c.frame[:3].tolist(),
                                surface=any(g in surfaces for g in c.geom))
        else:
            last_contact = None
        previous = e
    if not np.isfinite(data).all() or abs(d.time - t0 - duration) > 1e-5:
        raise ArithmeticError('Invalid integration or unexpected reset')
    z, vz, speed, energy, dep, count, motor, gas, kinetic, error, x, y = data.T
    if samples is not None:
        samples.append(np.column_stack((np.arange(n)*dt,z,energy-energy[0],motor)))
    rebound = z - np.minimum.accumulate(z)
    growth = energy - np.minimum.accumulate(energy)
    tail = slice(-round(.2 / dt), None)
    return dict(start_xyz=[x[0], y[0], z[0]], end_xyz=[x[-1], y[-1], z[-1]],
                initial_speed=speed[0], max_speed=speed.max(), max_vz=vz.max(),
                z_min=z.min(), z_max=z.max(), rebound_m=rebound.max(),
                body_time_s=when_body, peak_penetration_mm=dep.max() * 1e3,
                max_contact_count=int(count.max()), max_motor_nm=motor.max(),
                initial_energy_j=energy[0], peak_above_initial_j=energy.max() - energy[0],
                peak_rise_j=growth.max(), max_kinetic_j=kinetic.max(),
                gas_work_range_j=np.ptp(gas), gas_power_error_w=error.max(), worst_step=worst,
                final_speed_max=speed[tail].max(), final_penetration_mm=dep[tail].max() * 1e3,
                final_contact_ratio=float((count[tail] > 0).mean()),
                warnings=int(d.warning.number.sum()))


def drive(scene, variant, held, grid=False, samples=None):
    with patch.dict(field.SPAWNS, {'F': (-10., -1.04, 0.)} if grid else {}):
        s = Live(scene, seed=SEED)
    p = s.p
    contact_model(p, variant)
    standing = []
    for _ in range(250 if grid and held == 0 else 100):
        s.tick()
        standing.append([p.tilt(), -min(p.d.contact.dist, default=0.) * 1e3,
                         all(any(g in c.geom for c in p.d.contact) for g in p.wheel_geoms)])
    if held:
        s.key('W')
    tilt = [p.tilt()]
    for _ in range(held):
        s.tick()
        tilt.append(p.tilt())
    base = np.asarray(standing)[-50:]
    row = dict(scene=scene, case='grid_live' if grid else 'live', w_ticks=held,
               initial_phase=s.phase, drive_max_tilt=max(tilt), vx=p.d.qvel[0],
               stand_peak_tilt=base[:, 0].max(), stand_penetration_mm=base[:, 1].max(),
               stand_both_wheels=base[:, 2].mean())
    if s.phase != 'DRIVE':
        return row
    s.key('R')
    assert s.phase == 'OFF' and not s.command()[1]
    row.update(trace(p, 1.5 if held else 4.,samples))
    return row


def run(args):
    old, variant, batch = args
    with ExitStack() as stack:
        if old:
            stack.enter_context(patch.object(chassis, 'model_xml',
                                partial(chassis.model_xml, segmented=False)))
            stack.enter_context(patch.object(field, 'flat_lanes', lambda: ()))
            stack.enter_context(patch.object(field, 'sink_lanes', lambda h: None))
        rows = []
        if batch == 'live':
            for held in (0, 50, 100, 150, 190):
                rows.append(drive('F', variant, held))
            for held in (0, 50):
                rows.append(drive('F', variant, held, True))
            if not old:
                rows.append(drive('J', variant, 75))
        elif batch == 'flat':
            rows = [drive('1', variant, held) for held in (0, 50, 100)]
        else:
            scene = '1' if batch == 'drop1' else 'F'
            p = Arena(field=None if scene == '1' else 'F', motors=DEFAULT)
            contact_model(p, variant)
            for name, x, y, pitch, roll in (IMPACTS[:5] if scene == '1' else IMPACTS):
                p.reset(pitch, roll, seed=SEED, spawn=(x, y, 0.))
                p.d.qpos[2] += .24
                p.d.qvel[0] = 2.
                p.d.qvel[p.qv[1::3]] = 2. / chassis.RADIUS
                mj.mj_forward(p.m, p.d)
                rows.append(dict(scene=scene, case=name, pitch=pitch, roll=roll,
                                 **trace(p, 1.2)))
    for row in rows:
        row.update(legacy=old, contact=variant)
    return rows


def road(args):
    """Verify the contact choice has not broken the existing J takeoff."""
    variant, shift = args
    s = Live('J', seed=SEED)
    p = s.p
    contact_model(p, variant)
    s.key('W')
    if shift:
        s.key('SHIFT')
    for _ in range(240):
        if s.ready:
            break
        s.tick()
    s.key('7')
    s.key('7', False)
    for _ in range(180):
        if s.phase in ('PRELOAD', 'JUMP'):
            break
        s.tick()
    takeoff = s.phase
    trigger = p.d.qpos[:3].tolist()
    s.key('W', False)
    for _ in range(195):
        s.tick()
    ok = bool(p.monitor and p.monitor.ok and not p.monitor.body and
              not p.monitor.face and p.tilt() < 6. and s.event == 'TOP')
    return dict(scene='J', contact=variant, shift=shift, ok=ok, event=s.event,
                phase=takeoff, trigger_xyz=trigger, final_xyz=p.d.qpos[:3].tolist(),
                tilt=p.tilt(), body=bool(p.monitor and p.monitor.body),
                face=bool(p.monitor and p.monitor.face))


def plot_rebound():
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot as plt
    samples=[]
    with patch.object(chassis,'model_xml',partial(chassis.model_xml, segmented=False)), \
         patch.object(field,'flat_lanes',lambda: ()), patch.object(field,'sink_lanes',lambda h: None):
        before=drive('F','hard',100,samples=samples)
    after=drive('F','installed',100,samples=samples)
    assert before['rebound_m']>1. and after['rebound_m']<.15
    np.savetxt(RESULTS/'passive_f100.csv',np.column_stack((samples[0],samples[1][:,1:])),
               delimiter=',',fmt='%.8f',comments='',
               header='seconds,old_com_z_m,old_delta_E_J,old_peak_motor_Nm,new_com_z_m,new_delta_E_J,new_peak_motor_Nm')
    plt.rcParams.update({'font.sans-serif':['Microsoft YaHei','SimHei','DejaVu Sans'],
                         'axes.unicode_minus':False,'font.size':10,'text.color':'#172C3E',
                         'axes.labelcolor':'#365369','xtick.color':'#365369','ytick.color':'#365369'})
    fig,axes=plt.subplots(2,1,figsize=(8.4,5.7),sharex=True,dpi=150)
    fig.subplots_adjust(left=.125,right=.96,bottom=.13,top=.80,hspace=.32)
    fig.text(.08,.93,'同一组按键下，失能后的质心轨迹与机械能',size=16,weight='bold')
    fig.text(.08,.867,'F 场地   /   静置 2 秒，按住 W 行驶 2 秒后按 R   /   两次试验的六路电机力矩均为零',color='#435E70')
    for ax in axes:
        ax.spines[:].set_visible(False)
        ax.grid(axis='y',color='#DEE7EB')
        ax.set_xlim(0,1.5)
        ax.tick_params(length=0,pad=6)
    axes[0].set_ylabel('质心高度（m）')
    axes[1].set_ylabel('机械能变化（J）')
    axes[1].set_xlabel('按下 R 后的时间（秒）')
    for series,label,col in zip(samples,['修正前','修正后'],['#C15D32','#007770']):
        for i,ax in enumerate(axes):ax.plot(series[:,0],series[:,i+1],lw=2.0,color=col,label=label)
    axes[0].legend(loc='upper right',frameon=False,ncol=2)
    fig.savefig(RESULTS/'passive_f100.png')
    plt.close(fig)
    print('F rebound m',before['rebound_m'],after['rebound_m'])


def re_enable(case):
    scene,n=case
    s=Live(scene, seed=SEED)
    for _ in range(100):s.tick()
    if n:s.key('W')
    for _ in range(n):s.tick()
    s.key('R')
    for _ in range(150):
        s.tick()
        assert s.phase=='OFF' and not abs(s.p.d.actuator_force[:6]).max()
    s.key('R')
    peak=0.
    for _ in range(180):
        s.tick()
        peak=max(peak,s.p.tilt())
    return dict(scene=scene,forward_ticks=n,settle_s=3.,kind=s.kind,peak=peak,end=s.p.tilt(),
                guard=s.guard,phase=s.phase,ok=bool(s.phase=='DRIVE' and s.p.tilt()<6 and not s.guard))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--compare', action='store_true')
    parser.add_argument('--road', action='store_true')
    parser.add_argument('--workers', type=int, default=4)
    parser.add_argument('--plot', action='store_true')
    parser.add_argument('--enable', action='store_true')
    opts = parser.parse_args()
    if opts.enable:
        with ProcessPoolExecutor(max_workers=opts.workers) as pool:
            rows=list(pool.map(re_enable,[(scene,n) for scene in '1F' for n in (0,50,100,150)]))
        (RESULTS/'re_enable.json').write_text(json.dumps(rows,indent=2,allow_nan=False))
        print('Re-enable',sum(r['ok'] for r in rows),'of',len(rows))
        assert all(r['ok'] for r in rows)
        return
    if opts.plot:return plot_rebound()
    if opts.road:
        configs = [*CONTACTS, 'installed']
        inputs = [(v, shift) for v in configs for shift in (False, True)]
        with ProcessPoolExecutor(max_workers=opts.workers) as pool:
            rows = list(pool.map(road, inputs))
        for r in rows:
            print(r['contact'], r['shift'], r['event'], r['tilt'], r['ok'])
        (RESULTS / 'passive_road.json').write_text(
            json.dumps(dict(seed=SEED, rows=rows), indent=2, allow_nan=False), encoding='utf-8')
        assert all(r['ok'] for r in rows if r['contact']=='installed')
        return
    cases = [(old, v, b) for old in ((True, False) if opts.compare else (False,))
             for v in (CONTACTS if opts.compare else ['installed']) for b in ('live', 'dropF')]
    cases += [(old, 'hard' if opts.compare else 'installed', b)
              for old in ((True, False) if opts.compare else (False,)) for b in ('flat', 'drop1')]
    rows = []
    with ProcessPoolExecutor(max_workers=opts.workers) as pool:
        for case, batch in zip(cases, pool.map(run, cases)):
            rows.extend(batch)
            print(case, 'peak J', round(max(r.get('peak_rise_j', 0) for r in batch), 3),
                  'rebound m', round(max(r.get('rebound_m', 0) for r in batch), 3), flush=True)
    path = RESULTS / ('passive_compare.json' if opts.compare else 'passive.json')
    path.write_text(json.dumps(dict(seed=SEED, mujoco=mj.__version__, rows=rows),
                               indent=2, allow_nan=False), encoding='utf-8')
    if not opts.compare:
        assert all(r['warnings']==0 and r['max_motor_nm']==0. for r in rows)
        assert all(r['peak_above_initial_j']<.1 for r in rows), 'Unpowered energy exceeded initial value'
        assert all(r['rebound_m']<.15 for r in rows if r['case']=='live')


if __name__ == '__main__':
    main()
