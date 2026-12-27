"""Replay the short screening sweep for the optional 30 cm descent prior.

Only use this sweep to shortlist candidates. check_descent62.py scores the
longer closed loop, smaller drops and withheld operator timings separately.
"""
from concurrent.futures import ProcessPoolExecutor
import numpy as np

from check_drop62 import cases, preview, ROOT
from check_transition62 import Log


# Extension for descending frames [8,10), [10,13), [13,16), common swing.
TRIALS = [(.25, .12, 0., 0.), (.25, .1, -.04, 0.), (.25, .18, 0., .04),
          (.25, .14, -.025, .025), (.22, .13, -.04, .005), (.21, .18, .05, .04),
          (.26, .2, .03, .02), (.25, .17, -.06, .01)]


def run(job):
    c, params = job
    s = preview(ROOT/'runs/impact61/final.onnx').controller(c['course'], c['seed'])
    log = s.p.monitor = Log(s.p, dict(height_cm=0, drive_ticks=0, idle_ticks=c['idle_ticks']))
    a, b, tail, swing = params
    original = s.command
    active = False

    def command():
        nonlocal active
        i = s.drop_index
        u, on = original()
        if i == 8:
            z = [row[1] for row in s.recent_imu]
            active = len(z) == 5 and max(z) < 8. and sum(z) < 17.5
        if i == 0:
            active = False
        if active and on and not s.guard and s.phase == 'DRIVE' and 8 <= i < 16:
            e = a if i < 10 else b if i < 13 else tail
            u = u + np.array([e+swing, 0., -e+swing]*2)
        return u, on

    s.command = command
    for k in range(-c['idle_ticks'], 190):
        if k == 0:
            if c['boost']:
                s.key('SHIFT')
            s.key('W')
        if k == c['release_tick']:
            s.key('W', False)
            if c['boost']:
                s.key('SHIFT', False)
        s.tick()
    return dict(seed=c['seed'], stop=c['release_tick'] is not None, guard=bool(s.guard),
                peak_tilt=round(max(row[5] for row in log.rows), 2),
                body_peak_n=round(log.peak, 2))


if __name__ == '__main__':
    designs = [c for c in cases() if c['course'] == '/' and c['seed'] in (31, 33, 35, 36)]
    with ProcessPoolExecutor(2) as pool:
        for params in TRIALS:
            rows = list(pool.map(run, [(c, params) for c in designs]))
            print(params, rows, flush=True)
