"""Keeps the cap steady enough to drive behind.

The raw cap is worked out again every second from inputs that move in steps:
the heating cycles by kilowatts, and the charge left is recomputed as the km
count down. Left alone the set speed would wander by several km/h. So a new cap
only counts once it is HOLD away from the one in force, and even then the cap in
force walks towards it by STEP every STEP_S.
"""
KMH = 1 / 3.6
HOLD = 2 * KMH
STEP = 1 * KMH
STEP_S = 5.0


def follow(prev: float | None, x: float, dt: float, tau: float) -> float:
  """First-order lag: moves dt/tau of the way to x; the first value is taken as is."""
  if prev is None:
    return x
  return prev + (x - prev) * min(max(dt, 0.0) / tau, 1.0)


class CapFilter:
  def __init__(self):
    self.out: float | None = None
    self._t_move = 0.0

  def update(self, raw: float | None, now: float) -> float | None:
    if raw is None:
      self.out = None
      return None
    if self.out is None:
      self.out, self._t_move = raw, now
      return raw
    diff = raw - self.out
    if abs(diff) >= HOLD and now - self._t_move >= STEP_S:
      self.out += STEP if diff > 0 else -STEP
      self._t_move = now
    return self.out
