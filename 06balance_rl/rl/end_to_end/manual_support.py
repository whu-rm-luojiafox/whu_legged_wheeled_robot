"""Causal jump and touchdown estimator, 50 Hz.

Only IMU and shaft encoders are read. The two angular differences are monotone
extension proxies over the operating stroke, not calibrated ground reaction
forces. A positive estimate is evidence for a repeat, never an impulse command.
"""
from math import isfinite


class Support:
    """Reset at the start of each jump. Sample after each 20 ms control period.

    airborne and landed latch within the jump. ready requires current stability.
    gravity is [-R20, R22, R21], accel is IMU specific force in m/s² (z up).
    angles and rates are [hip, wheel, knee] twice in shaft radians and rad/s.
    Missing or invalid IMU data disables auto-repeat until reset.
    """
    def __init__(self):
        self.reset()

    def reset(self):
        self.airborne = self.landed = self.ready = self.fault = False
        self._thrust = False
        self._unloaded = 0
        self._low = [float('inf'), float('inf')]
        self._extending = [False, False]
        self._impact = [0, 0]
        self._loaded = self._stable = 0

    def update(self, gyro, gravity, angles, rates, accel=None):
        self.ready = False
        if self.fault:
            return
        if (accel is None or len(accel)!=3 or len(gyro)!=3 or len(gravity)!=3
                or len(angles)!=6 or len(rates)!=6 or
                not all(isfinite(x) for group in (gyro, gravity, angles, rates, accel)
                        for x in group)):
            self.fault = True
            return
        q = (angles[0]-angles[2], angles[3]-angles[5])
        dq = (rates[0]-rates[2], rates[3]-rates[5])
        z = accel[2]
        if not self.airborne:
            # The first acceleration pulse can be caused by lifting the legs.
            # Require a propulsive stroke AND unloading AND a fast tuck.
            if min(dq)>5. and min(q)>-.60 and z>11.:
                self._thrust = True
            self._unloaded = self._unloaded+1 if self._thrust and z<4. else 0
            if self._unloaded<2 or max(dq)>-6.:
                return
            self.airborne = True

        if not self.landed:
            # Re-extension from the tuck precedes compression. Both legs must
            # show this reversal within 60 ms, accompanied by upward impulse.
            for k in (0, 1):
                self._low[k] = min(self._low[k], q[k])
                if self._low[k]<-1. and q[k]-self._low[k]>.07 and dq[k]>3.:
                    self._extending[k] = True
                self._impact[k] = max(0, self._impact[k]-1)
                if self._extending[k] and dq[k]<-1. and z>11.:
                    self._impact[k] = 4
            self._loaded = self._loaded+1 if min(self._impact) and z>7. else 0
            if self._loaded<2:
                return
            self.landed = True

        # A strike is not a recovery. Recheck both sets of encoders, attitude,
        # angular velocity and load on every sample, including after a bounce.
        stable = (gravity[1]>.996 and abs(gyro[0])<.32 and abs(gyro[1])<.32
                  and abs(gyro[2])<.35 and 4.5<z<16.
                  and max(abs(rates[k]) for k in (0,2,3,5))<1.65
                  and abs(rates[1]-rates[4])<3.5 and abs(q[0]-q[1])<.14)
        self._stable = self._stable+1 if stable else 0
        self.ready = self._stable>=5
