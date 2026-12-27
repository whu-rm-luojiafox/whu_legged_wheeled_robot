"""V9 simulation only. Bounded recovery of a settled fore/aft lean.

The outer command filter never consumes the MuJoCo contact monitor. Gravity
projection represents the chassis IMU attitude. The original guard retains
authority over drive keys and is solely responsible for releasing its lock.
"""
import numpy as np
from drive import R

HIPS = [0, 2, 3, 5]


class Recovery:
    def __init__(self, s):
        self.s = s
        self.original, self.key0, self.tick0 = s.command, s.key, s.tick
        self.reset()
        s.command, s.key, s.tick = self.command, self.key, self.tick

    def reset(self):
        self.state = 'IDLE'
        self.reason = ''
        self.active = self.latched = False
        self.tick_count = self.attempts = self.quiet = self.still = 0
        self.direction = 0
        self.unconfirmed = False

    def key(self, key, down=True):
        if down and key == 'R':
            self.reset()
        elif down and self.active:
            if key == ' ':
                self.finish('operator stop')
            else:
                self.s.message('Recovering | Space stop, R disable')
                return
        self.key0(key, down)

    def finish(self, reason):
        self.active = False
        self.reason = reason
        self.quiet = self.still = 0

    def tick(self):
        s = self.s
        previous = s.phase
        result = self.tick0()
        if not s.op.enabled:
            self.reset()
            self.state = 'OFF'
            return result
        if previous == 'LAND' and s.phase == 'DRIVE' and s.event == 'UNCONFIRMED':
            # Timeout is not proof of stable wheel support. Retain the existing
            # safety veto and stop repeats while waiting for the quiet check.
            self.unconfirmed = True
            s.button.release()
            s.op.stop()
            s.guard = True
            s.upright = 0
        if not s.guard:
            self.unconfirmed = False
        if not self.active:
            if s.severe:
                self.state = 'SEVERE'
            elif self.unconfirmed:
                self.state = 'UNCONFIRMED'
            elif s.guard:
                self.state = 'LOCKED'
            else:
                self.state = 'IDLE'
        return result

    def command(self):
        s = self.s
        if (s.phase != 'DRIVE' or not s.op.enabled or s.severe or s.drop_index >= 0
                or getattr(getattr(s, 'perch', None), 'state', None) == 'active'):
            self.still = self.quiet = 0
            if self.active:
                self.finish('mode change')
            return self.original()

        p = s.p
        d = p.d
        pitch, roll, up = d.xmat[p.base, 6:9]
        pitch = -float(pitch)
        gyro = d.sensor('chassis_gyro').data
        z = float(d.sensor('chassis_accel').data[2])
        q, rates = d.qpos[p.qp], d.qvel[p.qv]
        legs = q[HIPS].reshape(2, 2)
        speed = max(abs(rates[1::3])) * R
        quiet = (np.linalg.norm(gyro) < .22 and speed < .09 and
                 np.max(abs(rates[HIPS])) < .4 and 7. < z < 13.)
        self.quiet = self.quiet+1 if quiet and up > .998 else 0
        if self.quiet >= 25 and not s.guard:
            if self.active:
                self.finish('upright')
                s.message('Balance recovered | drive keys ready')
            self.latched = False

        if not self.active:
            # Only one attempt per incident. Do not infer a blocked chassis
            # from an ordinary stop on a slope or from a one-frame impact.
            front = (.17 < pitch < .43 and np.all((legs[:,0] > .29) &
                      (legs[:,0] < .68) & (legs[:,1] > .68) & (legs[:,1] < 1.25)))
            back = (-.49 < pitch < -.25 and np.all((legs[:,0] < -.5) &
                     (legs[:,0] > -.95) & (legs[:,1] < .3) & (legs[:,1] > -.3)))
            eligible = (not self.latched and not s.button.down and not s.op.spin
                        and not s.op.held and abs(s.op.speed) < .015 and abs(s.op.turn) < .015
                        # A guard freezes V5's post-descent delay. Its actual
                        # descent was already cleared before this observation.
                        and not s.cooldown and (s.guard or not s.drop_delay) and s.driver.active
                        and quiet and up > .86 and abs(roll) < .08
                        and np.max(abs(legs[0]-legs[1])) < .09 and (front or back))
            self.still = self.still+1 if eligible else 0
            if self.still < 12:
                return self.original()
            self.direction = 1 if front else -1
            self.reason = 'forward lean' if front else 'rear lean'
            self.start = q.copy()
            self.start[1::3] = 0.
            self.active = self.latched = True
            self.attempts += 1
            self.tick_count = self.quiet = 0
            self.state = 'UNLOAD'
            s.op.stop()
            s.button.release()
            s.motion = False
            s.message('Recovering | Space stop, R disable')

        self.tick_count += 1
        if self.state == 'SETTLE':
            if self.tick_count >= 200:
                self.finish('not settled')
                s.message('Recovery incomplete | R to disable')
            return self.original()
        # The direction-dependent targets are a shallow fold toward the
        # centre of support. Stop as soon as gravity and pitch rate predict
        # alignment. The 50 Hz history is still advanced by the old driver.
        forward = self.direction > 0
        centre, half, wheel, span, lead = ((.12,.94,7.,30,.13) if forward
                                           else (.39,.75,-6.,23,.10))
        centred = (self.tick_count > 13 or self.direction*pitch < .10)
        if (self.tick_count > span or up < .82 or abs(roll) > .16
                or (centred and self.direction*(pitch+lead*gyro[1]) < .06)):
            self.state = 'SETTLE'
            s.driver.ref = float(q[1::3].mean())
            return self.original()
        u, on = self.original()
        if not on:
            self.finish('disabled')
            return u, on
        f = self.tick_count / span
        target = np.array((centre-half, wheel, centre+half)*2)
        return self.start+(target-self.start)*f*f*(3.-2.*f), on


def attach(s):
    if s.driver is not None and not hasattr(s, 'recovery9'):
        s.recovery9 = Recovery(s)
    return s
