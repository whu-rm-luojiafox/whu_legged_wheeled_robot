"""V7 optional landing adapter. All runtime inputs are proprioceptive."""
from hashlib import sha256
import json

import numpy as np
from drive import ROOT
from descent7 import direct_descent
from manual_prior import LAUNCH, RAMP, CRUISE


def _checked_fit(name, digest, steps, limits):
    raw = (ROOT / 'runs' / name / 'policy.json').read_bytes()
    if sha256(raw).hexdigest() != digest:
        raise ValueError(f'Unexpected landing prior in {name}')
    params = np.asarray(json.loads(raw)['mean'], dtype=float)
    if (params.shape != (steps, 3) or not np.isfinite(params).all()
            or np.any(np.abs(params) > limits)):
        raise ValueError(f'Invalid landing parameters in {name}')
    params.flags.writeable = False
    return params


class Landing7Mixin:
    """Put before ManualV5 in the preview MRO. Does not intercept power or keys."""
    landing7_step = -1
    descent7_params = _checked_fit(
        'descent7_a', '5bd35c41e0d23f7f5d4f74d873e60aeeda9d451a2ad097d14a509f980ad65856',
        4, (.17, .22, 5.))
    descent7_active = False
    landing7_wait = 0
    landing7_params = _checked_fit(
        'landing7_a', '81be957d3f048f34a1421e67c13e999477c4a97f67e233609aca5a5d0cb8821c',
        5, (.24, .26, 7.))

    def reset_transitions(self):
        super().reset_transitions()
        self.landing7_step = -1
        self.landing7_wait = 0
        self.descent7_active = False

    def _can_buffer7(self):
        return (self.op.enabled and not self.guard and not self.chain_active
                and not self.absorbing and self.motion and not self.support.fault
                and self.support.airborne and (self.mode == CRUISE or
                    (self.mode == RAMP and self.jump_speed < 1.70))
                and getattr(self.driver, 'late', False))

    def command(self):
        if self.drop_index < 0:
            self.descent7_active = False
        jump = self.phase == 'JUMP'
        if self.phase not in ('JUMP', 'LAND') or not self._can_buffer7():
            self.landing7_step = -1
            self.landing7_wait = 0
        elif (self.landing7_step < 0 and jump and self.index == LAUNCH
                and not self.support.landed):
            self.landing7_step = 0
            self.landing7_start = self.last_u.copy()

        k = self.landing7_step
        if k < 0:
            if self.descent7_params is not None and self.drop_index >= 0:
                t = self.drop_index
                u, on = super().command()
                return direct_descent(self, u, on, t), on
            return super().command()

        self.landing7_step += 1
        # Never wait for more than 80 ms. Keep the pre-handoff reference
        # separate from the correction so that it cannot accumulate.
        if (jump and self.index == LAUNCH and not self.support.landed
                and self.landing7_wait < 4):
            self.landing7_wait += 1
            u, on = self.landing7_start, True
        else:
            u, on = super().command()

        if not on or k >= 10:
            return u, on
        c, e, w = self.landing7_params[k//2]
        return u + np.array((c+e, w, c-e) * 2), on
