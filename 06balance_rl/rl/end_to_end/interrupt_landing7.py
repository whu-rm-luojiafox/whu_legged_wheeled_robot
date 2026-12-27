"""Simulated R-off during late landing, loaded recovery and direct descent."""
import json
from unittest.mock import patch
import numpy as np

from drive import ROOT
from fit_landing7 import source as jumped, branch
from fit_descent7 import source as passive


def test(direct, delay):
    s = branch(passive(35,22,0) if direct else jumped(2,35))
    for _ in range(delay):
        s.tick()
    if direct:
        assert s.descent7_active and s.drop_index >= 0
    else:
        assert s.landing7_step == delay
    state = s.phase
    s.key('R')
    s.key('R',False)
    peak = np.zeros(6)
    substep = s.p.substep
    count = 0

    def observe():
        nonlocal count
        substep()
        count += 1
        np.maximum(peak, np.abs(s.p.d.actuator_force[:6]), out=peak)

    with patch.object(s.p,'substep',observe):
        for _ in range(25):
            _, on = s.tick()
            assert not on and not s.op.enabled and s.phase == 'OFF'
            assert not s.descent7_active and s.landing7_step == -1 and s.landing7_wait == 0
            assert not s.button.down and not s.button.repeat and not s.motion
    return dict(direct=direct, delay=delay, phase=state, substeps=count, peak_nm=peak.tolist(),
                ok=bool(count == 400 and peak.max() < 1e-8))


if __name__ == '__main__':
    rows = [test(direct,delay) for direct in (True,False) for delay in (1,2,5,8)]
    assert all(row['ok'] for row in rows)
    with (ROOT/'results/landing7_interrupt.json').open('x',encoding='utf-8') as f:
        json.dump(rows,f,indent=2,allow_nan=False)
    print(len(rows), 'interruption checks,',sum(row['substeps'] for row in rows),'substeps')
