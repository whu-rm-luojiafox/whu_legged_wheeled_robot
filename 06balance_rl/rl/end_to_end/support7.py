"""V7 simulation: preserve fast bilateral leg compression between 50 Hz ticks.

No range, surface identity, contact truth or world-space position is consumed.
Only the IMU and six shaft encoders augment the manual rolling-jump observer.
"""
from math import isfinite

import numpy as np

from drive import R
from manual_prior import RAMP
from manual_support import Support


class BurstSupport(Support):
    """Keep the 50 Hz latch and add an independent sustained compression check.

    At 1.25 ms/substep, eight consecutive samples represent 10 ms, including
    the substeps missed between IMU/control updates. The deployed sampling
    rate and sensor latency would need separate validation.
    """
    def reset(self):
        super().reset()
        self.last_z = 0.
        self.from_burst = False
        self._start_frame()

    def _start_frame(self):
        self.streak = self.longest = self.samples = 0

    def sample(self, rates, z):
        if self.fault or self.landed or not self.airborne:
            return
        if len(rates) != 6 or not isfinite(z) or not all(map(isfinite, rates)):
            self.fault = True
            self.ready = False
            return
        self.samples += 1
        compressing = (rates[0] - rates[2] < -1. and rates[3] - rates[5] < -1.)
        self.streak = self.streak + 1 if compressing and z > 11. else 0
        self.longest = max(self.longest, self.streak)

    def update(self, gyro, gravity, angles, rates, accel=None):
        super().update(gyro, gravity, angles, rates, accel)
        if not self.fault:
            z = float(accel[2])
            if (self.airborne and not self.landed and all(self._extending)
                    and self.last_z > 11. and z > 11.
                    and self.samples == 16 and self.longest >= 8):
                self.landed = True
                self.from_burst = True
            self.last_z = z
        self._start_frame()


class _SampleWindow:
    def __init__(self, support, monitor):
        self.support = support
        self.monitor = monitor

    def observe(self, plant):
        d = plant.d
        self.support.sample(d.qvel[plant.qv], d.sensor('chassis_accel').data[2])
        if self.monitor is not None:
            self.monitor.observe(plant)


class Support7Mixin:
    """Place before ManualV5. No changes to ordinary balanced repeat requests."""
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.support = BurstSupport()

    def _rolling_request(self):
        return (self.chain_enabled and not self.chain_active and self.op.enabled
                and not self.guard and not self.cooldown and self.motion
                and self.button.down and self.button.repeat and self.phase == 'JUMP'
                and self.mode == RAMP and not self.op.spin and 'W' in self.op.held
                and not self.op.held.intersection(('A', 'D', 'Q', 'E', 'S', 'X', 'C'))
                and not self.support.fault and self.support.airborne)

    def tick(self):
        # Observe only an armed, moving, airborne repeat. Leave the viewer and
        # evaluation monitors intact, including on an exception or interruption.
        if not self._rolling_request() or self.support.landed:
            return super().tick()
        p = self.p
        old = p.monitor
        p.monitor = _SampleWindow(self.support, old)
        try:
            return super().tick()
        finally:
            p.monitor = old

    def can_chain(self):
        if not (self._rolling_request() and self.support.landed and 19 <= self.index <= 21
                and 1.75 <= self.jump_speed <= 1.96):
            return False
        # Recheck all physical conditions at every candidate tick. Rebound
        # still uses the original network and enters at its local index 20.
        p = self.p
        m = p.d.xmat[p.base]
        gyro = p.d.sensor('chassis_gyro').data
        z = p.d.sensor('chassis_accel').data[2]
        q = p.d.qpos[p.qp].reshape(2, 3)
        dq = p.d.qvel[p.qv].reshape(2, 3)
        rolling = dq[:, 1] * R / self.jump_speed
        return (np.min(rolling) > .92 and np.max(rolling) < 1.20
                and m[8] > .996 and abs(m[7]) < .036
                and abs(gyro[0]) < .70 and abs(gyro[1]) < 1.55 and abs(gyro[2]) < .60
                and 10. < z < 35. and np.max(abs(q[:, 0] - q[:, 2] + 1.17)) < .10
                and np.max(abs(dq[:, 0] - dq[:, 2])) < 3.0
                and abs(dq[0, 1] - dq[1, 1]) < 5.0)
