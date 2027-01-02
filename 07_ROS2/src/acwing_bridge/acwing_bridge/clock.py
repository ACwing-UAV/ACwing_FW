"""Time of the drone to time of the PC.

A frame arrives later than it was made, never earlier: the smallest difference seen is the best estimate of the
offset. It may grow slowly, because the two clocks do not run at the same speed.
"""

WRAP_US = 2 ** 32


class DroneClock:
    def __init__(self, drift=1e-4, jump_s=2.0):
        self.drift, self.jump_s = drift, jump_s
        self._last = None                      # (t_us, t of the drone without wraps, time of arrival), s

    def stamp(self, t_us, arrival):
        """Time of the PC, in s, of a sample taken at ``t_us`` on the drone and received at ``arrival``."""
        t_us = int(t_us)
        if self._last is None:
            return self._restart(t_us, arrival)
        last_us, t, last_arrival = self._last
        step, waited = ((t_us - last_us) % WRAP_US) * 1e-6, arrival - last_arrival
        if abs(step - waited) > self.jump_s:   # the drone restarted, or the clock of the PC was set
            return self._restart(t_us, arrival)
        t += step
        self._offset = min(self._offset + self.drift * max(waited, 0.0), arrival - t)
        self._last = (t_us, t, arrival)
        return t + self._offset

    def _restart(self, t_us, arrival):
        t = t_us * 1e-6
        self._offset = arrival - t
        self._last = (t_us, t, arrival)
        return arrival
