"""Compare real substep support to the sampled support latch in the T replay."""
import argparse
import json
from unittest.mock import patch

from arena import Arena
from review62_chain import audit
from drive import ROOT
from explore62 import Preview62
from manual_v5 import ManualV5


def sample(job):
    history = []
    tick = ManualV5.tick

    def record(s):
        if s.button.count == 1 and 16 <= s.index <= 25:
            p = s.p
            q = p.d.qpos[p.qp].reshape(2, 3)
            dq = p.d.qvel[p.qv].reshape(2, 3)
            history.append(dict(index=s.index, ms=20*s.index, phase=s.phase,
                                confirmed=bool(s.support.landed),
                                unloaded=bool(s.support.airborne),
                                impact_latches=list(map(int, s.support._impact)),
                                extension_detected=list(map(bool, s.support._extending)),
                                impulse_ticks=int(s.support._loaded),
                                angle_diff=(q[:,0]-q[:,2]).tolist(),
                                rate_diff=(dq[:,0]-dq[:,2]).tolist(),
                                accel_z=float(p.d.sensor('chassis_accel').data[2]),
                                observed_both_ms=1000*s.footing.loaded*p.m.opt.timestep))
        return tick(s)

    with patch.object(ManualV5, 'tick', record):
        row = audit(job)
    return row, history


def substeps(model, ref):
    """Observe the unmodified plant at 800 Hz. Do not feed extra samples back."""
    step = Arena.substep
    result = []
    for seed in (81253, 81255):
        for tick in range(59, 65):
            record = []

            def watch(p):
                step(p)
                v = p.d.qvel[p.qv].reshape(2, 3)
                # mj_step has advanced velocities. The IMU is refreshed separately
                # by Arena.advance after envelope.update and mj_forward. Only use
                # control-rate accelerometer readings from the frames above.
                record.append(list(map(float, v[:, 0] - v[:, 2])))

            with patch.object(Arena, 'substep', watch):
                row, history = sample((model, tick, seed))
            expected = next(r for r in ref['rows'] if r['seed']==seed
                            and r['w_to_7_s']==round(.02*tick, 2))
            assert row == expected and row['starts'][0] == 0.
            start = (row['wait'] + tick) * 16
            trace = []
            for n in range(288, 321):
                left, right = record[start+n-1]
                trace.append(dict(ms=n*1.25, rate_diff=[left, right],
                                  bilateral=left < -1 and right < -1))
            for n in (0, 16, 32):
                h = next(h for h in history if h['ms'] == trace[n]['ms'])
                assert trace[n]['rate_diff'] == h['rate_diff']
            both = [r['ms'] for r in trace if r['bilateral']]
            print(seed, tick, row['checks'][0]['failed'], min(both, default=None), max(both, default=None))
            result.append(dict(seed=seed, press_tick=tick, frames=history, substeps=trace))
    with (ROOT/'results/review62_sampling.json').open('x', encoding='utf-8') as f:
        json.dump(result, f, indent=2, allow_nan=False)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--substeps', action='store_true')
    args = parser.parse_args()
    ref = json.loads((ROOT/'results/review62_chain.json').read_bytes())
    examples = []
    model = Preview62().model
    if args.substeps:
        substeps(model, ref)
        raise SystemExit
    for seed in (81253, 81255):
        row, history = sample((model, 61, seed))
        original = next(r for r in ref['rows'] if r['seed']==seed and r['w_to_7_s']==1.22)
        assert original == row
        print(seed, row['checks'][0]['failed'], history[4])
        examples.append(dict(seed=seed, row=row, history=history))
    with (ROOT/'results/review62_support.json').open('x', encoding='utf-8') as f:
        json.dump(examples, f, indent=2, allow_nan=False)
