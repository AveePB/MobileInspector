"""Timestamp smoothing for periodic serial frames (no ROS dependencies)."""


class StampFilter:
    """Turns jittery frame *arrival* times into smooth stamps.

    The firmware sends frames periodically, but USB/serial buffering can only ever
    *delay* a frame. The best estimate of when a frame was produced is therefore the
    lower envelope of the arrival times (the minimum-delay line), not their mean:

    * a frame arriving earlier than predicted pulls the stamp down at once (snap),
    * a later frame lifts it only slowly (`creep`), so occasional delays are ignored
      while a lasting change in delay is still followed,
    * the period is the running average of the stamp increments.

    Guarantees: stamps are strictly increasing and never later than the arrival time
    (a stamp in the future would break TF lookups downstream).
    """

    def __init__(self, creep: float = 0.05, period_gain: float = 0.05, resync_factor: float = 4.0):
        self.creep = creep
        self.period_gain = period_gain
        self.resync_factor = resync_factor
        self.period = None       # estimated frame period [s]
        self._x = None           # last stamp

    def update(self, arrival: float) -> float:
        if self._x is None:
            self._x = arrival
            return arrival
        if self.period is None:
            if arrival <= self._x:
                return self._x
            self.period = arrival - self._x
            self._x = arrival
            return arrival

        predicted = self._x + self.period
        residual = arrival - predicted
        if abs(residual) > self.resync_factor * self.period:
            # dropped frames, reconnect or clock jump: restart the phase
            self._x = max(arrival, self._x + 1e-6)
            return self._x

        stamp = arrival if residual < 0.0 else predicted + self.creep * residual
        stamp = min(stamp, arrival)
        if stamp <= self._x:
            stamp = self._x + 1e-6
        self.period = max(self.period + self.period_gain * ((stamp - self._x) - self.period), 1e-3)
        self._x = stamp
        return stamp
