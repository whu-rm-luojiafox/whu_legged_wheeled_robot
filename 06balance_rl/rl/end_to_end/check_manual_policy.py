"""CPU regression for the selected manual residual export and live keyboard path.

Run with python -B check_manual_policy.py. The scene stays flat. No keyboard
event depends on geometry. Contact diagnostics score each jump after the tick.
"""
from contextlib import ExitStack
import hashlib
import json
from unittest.mock import patch

import numpy as np
import torch
from torch import nn

import jump_terrain
import live_control
from manual_live import ManualLive, selected_manual
from manual_prior import ROOT, NIN, SEGMENTS


def forbidden(*args, **kwargs):
    raise AssertionError('Manual control queried terrain')


def block_terrain(stack):
    for mod, names in ((live_control, ('survey', 'recommended_gap')),
                       (jump_terrain, ('survey', 'sample', 'box', 'flat_road')),
                       (live_control.assist, ('find_ledge', 'field_gap', 'launch_gap')),
                       (live_control.twin, ('gap',)),
                       (live_control.road_fast, ('road_approach',))):
        for name in names:
            stack.enter_context(patch.object(mod, name, forbidden))
    for name in ('gap', 'goal_gap', 'step_mode'):
        stack.enter_context(patch.object(live_control.Live, name, property(forbidden)))


class Capture:
    """Save actual ONNX inputs and outputs without replacing the policy."""
    def __init__(self, net, samples):
        self.net, self.samples = net, samples

    def run(self, outputs, inputs):
        result = self.net.run(outputs, inputs)
        self.samples.append((inputs['proprio'].copy(), result[0].copy()))
        return result


def parity(path, samples):
    pt = path.with_suffix('.pt')
    # train_step.save writes the raw state_dict, but exports the final tanh.
    model = nn.Sequential(nn.Linear(NIN, 48), nn.Tanh(), nn.Linear(48, 32),
                          nn.Tanh(), nn.Linear(32, 3))
    model.load_state_dict(torch.load(pt, weights_only=True, map_location='cpu'))
    model.eval()
    x, actual = map(np.concatenate, zip(*samples))
    with torch.inference_mode():
        expected = model(torch.from_numpy(x)).tanh().numpy()
    err = np.abs(expected - actual)
    phases = len(np.unique(x[:, :SEGMENTS].argmax(1)))
    return dict(checkpoint_sha256=hashlib.sha256(pt.read_bytes()).hexdigest(),
                samples=len(x), phases=phases, max_abs=float(err.max()), mean_abs=float(err.mean()),
                ok=phases == SEGMENTS and bool(np.allclose(expected, actual, rtol=1e-5, atol=1e-6)))


def scenario(label, path, samples, *, landing_samples=None, height_key=None, duration=0, forward=0,
             repeats=1, release_w=False, cancel=None):
    s = ManualLive('1', seed=31, manual_path=path)
    s.residual.net = Capture(s.residual.net, samples)
    if s.feedback is not None and landing_samples is not None:
        s.feedback.net = Capture(s.feedback.net, landing_samples)
    for _ in range(100):
        s.tick()
    if height_key:
        s.key(height_key)
        for _ in range(duration):
            s.tick()
        s.key(height_key, False)
        for _ in range(80):
            s.tick()
    if forward:
        s.key('W')
        for _ in range(forward):
            s.tick()
    initial = float(s.op.height)
    errors = []
    s.key('7')
    if s.phase != 'PRELOAD':
        errors.append('press rejected')
    disarm_tick = {'PRELOAD': 0, 'JUMP': 16, 'LAND': 35}.get(cancel)
    if repeats == 1 and not cancel:
        s.key('7', False)
    released = None
    hops = []
    for t in range(300):
        if release_w and t == 6:
            s.key('W', False)
        if t == disarm_tick:
            if s.phase != cancel:
                errors.append('cancel missed expected phase')
            if cancel == 'JUMP' and (not s.footing.flew or s.footing.touch is not None):
                errors.append('cancel missed flight')
            s.key('R')
        if repeats > 1 and len(hops) == repeats and t == hops[-1]['tick'] + 16:
            released = t
            s.key('7', False)
            if not s.footing.flew or s.footing.touch is not None:
                errors.append('release missed flight')
        _, enabled = s.tick()
        if cancel and t >= disarm_tick:
            if (s.phase != 'OFF' or enabled or s.op.enabled or s.motion or
                    s.button.repeat or s.button.down or s.button.count or s.pending_repeat):
                errors.append('R did not disarm')
                break
            if t >= 60:
                break
            continue
        if s.button.count > len(hops):
            if hops and hops[-1]['balanced'] is None:
                errors.append('repeated before recovery')
            hops.append(dict(tick=t, speed=float(s.jump_speed), mode=int(s.mode),
                             flew=False, touched=False, impact=False, balanced=None))
        if not hops:
            continue
        h = hops[-1]
        h['flew'] |= bool(s.footing.flew)
        h['touched'] |= s.footing.touch is not None
        h['impact'] |= bool(s.footing.impact)
        if s.phase == 'DRIVE' and s.event == 'BALANCED' and h['balanced'] is None:
            h['balanced'] = t
    # Simulation-only independent physical check after the last frame.
    speed = float(np.linalg.norm(s.p.d.qvel[:2]))
    if cancel:
        if len(hops) != int(cancel != 'PRELOAD'):
            errors.append('unexpected launches before cancellation')
    else:
        if len(hops) != repeats or (repeats > 1 and released is None):
            errors.append('unexpected jump count')
        if any(not (h['flew'] and h['touched']) or h['balanced'] is None or h['impact'] for h in hops):
            errors.append('missed flight, touchdown, recovery or non-wheel contact')
        if s.phase != 'DRIVE' or s.guard or s.button.down or s.button.repeat:
            errors.append('did not return to drive')
        if abs(s.op.height-initial) > .002:
            errors.append('height not restored')
        if forward and any(h['speed'] <= .1 for h in hops):
            errors.append('no rolling launch')
        if release_w and abs(s.op.speed) > .01:
            errors.append('forward reference did not stop')
        if release_w and speed > .10:
            errors.append('still rolling after stop')
    return dict(label=label, height=initial, released_7_in_flight=released,
                final_speed_command=float(s.op.speed), final_planar_speed=speed,
                final_phase=s.phase, hops=hops, errors=errors)


def main():
    torch.set_num_threads(1)
    path = selected_manual()
    samples, landing_samples = [], []
    cases = dict(standing={}, low=dict(height_key='C', duration=45),
                 middle=dict(height_key='X', duration=40), high=dict(height_key='X', duration=90),
                 rolling_low=dict(height_key='C', duration=45, forward=155),
                 rolling_high=dict(height_key='X', duration=90, forward=155),
                 acceleration=dict(forward=45), hold=dict(forward=155, repeats=3),
                 stop=dict(forward=155, release_w=True), disarm_preload=dict(cancel='PRELOAD'),
                 disarm_jump=dict(cancel='JUMP'), disarm_land=dict(cancel='LAND'))
    with ExitStack() as stack:
        block_terrain(stack)
        rows = [scenario(name, path, samples, landing_samples=landing_samples, **kwargs) for name, kwargs in cases.items()]
    comparison = parity(path, samples)
    from landing_feedback import selected_feedback
    aux=selected_feedback()
    second=parity(aux,landing_samples) if aux else None
    if aux:print('Landing feedback', second)
    report = dict(model=str(path.relative_to(ROOT)), sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                  parity=comparison, landing_parity=second, cases=rows, passed=sum(not row['errors'] for row in rows))
    (ROOT/'results/manual_policy.json').write_text(json.dumps(report, indent=2, allow_nan=False), encoding='utf-8')
    print(report['model'], comparison, report['passed'], '/', len(rows))
    for row in rows:
        if row['errors']:
            print(row)
    if not comparison['ok'] or (second and not second['ok']) or report['passed'] != len(rows):
        raise SystemExit(1)


if __name__ == '__main__':
    main()
