"""Learns how thirsty this trip is from what the battery actually gives.

The battery's energy counter (HVEM_02, 50 Wh a count) falls as we drive. Over
the last WINDOW_KM above V_MIN, the energy it lost, less what the heating and electronics
took, against what the model's driving term predicted for the same stretch, is
the trip's scale: 1.15 means 15 % thirstier than the physics, from cold, wind,
rain or hills. The aux power (heating, 12 V) is measured, not modelled, so it
is taken off before the comparison.

Until the window holds TRUST_WH of energy, about 80 km, the estimate is
blended with 1.0: one count is 50 Wh and it falls in lumps, so a short
stretch says little. km_per_kwh is measured over the same fast stretches.
"""
from collections import deque

from openpilot.tavascan_eco.model import BASE_AUX_W, EnergyModel

COUNT_WH = 50.0
WINDOW_KM = 60.0
# Replaying four drives (2026-12-13) against the energy counter, learning from
# town driving or from the first 20 km made the 10 km forecast worse than the
# plain physics (bias +8 to +13 %): stop-go costs more than steady speed, and
# the counter falls in uneven lumps. Learning only above V_MIN and trusting it
# over ~80 km matched the physics on short trips and still adapts on long ones.
TRUST_WH = 15000.0
V_MIN = 80 / 3.6
MEASURE_WH = 500.0
SCALE_MIN, SCALE_MAX = 0.6, 1.8


class Calibrator:
  def __init__(self, model: EnergyModel | None = None):
    self._shape = model or EnergyModel()
    self.scale = 1.0
    self.km_per_kwh = None        # measured over the window, once it holds MEASURE_WH
    self.last_count = None
    self._hist: deque = deque()   # (km, used_wh, drive_wh, aux_wh), cumulative over fast stretches only
    self._km = self._used_wh = self._drive_wh = self._aux_wh = 0.0
    self._t = None
    self._fast = False            # speed at the last counter reading was above V_MIN

  def update(self, t: float, v: float, count: float | None, aux_w: float = BASE_AUX_W) -> float:
    if self._t is not None and self._fast:
      dt = min(max(t - self._t, 0.0), 2.0)
      dkm = max(v, 0.0) * dt / 1000.0
      self._km += dkm
      self._drive_wh += (self._shape.roll + self._shape.drag * v * v) * dkm
      self._aux_wh += aux_w * dt / 3600.0
    self._t = t
    if count is None:
      return self.scale
    if self.last_count is not None and self._fast:
      self._used_wh += (self.last_count - count) * COUNT_WH
    self.last_count = count
    self._fast = v >= V_MIN
    self._hist.append((self._km, self._used_wh, self._drive_wh, self._aux_wh))
    while len(self._hist) > 2 and self._km - self._hist[1][0] >= WINDOW_KM:
      self._hist.popleft()
    km0, u0, d0, a0 = self._hist[0]
    used = self._used_wh - u0
    drive = self._drive_wh - d0
    self.km_per_kwh = (self._km - km0) / used * 1000.0 if used >= MEASURE_WH else None
    if drive > 50.0:
      raw = (used - (self._aux_wh - a0)) / drive
      w = min(1.0, max(used, 0.0) / TRUST_WH)
      self.scale = min(max(w * raw + (1 - w) * 1.0, SCALE_MIN), SCALE_MAX)
    return self.scale
