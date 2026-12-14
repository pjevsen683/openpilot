"""Learns how thirsty this trip is from what the battery actually gives.

The battery's power (current times voltage, 0xCF) is integrated second by
second. Over the last WINDOW_KM above V_MIN, the energy it gave, less what the
heating and electronics took, against what the model's driving term predicted
for the same stretch at the same outside temperature, is the trip's scale:
1.15 means 15 % thirstier than the physics, from wind, rain or hills. The aux
power and the cold are measured, not learned, so they are taken off first.

Until the window holds TRUST_WH of energy, about 80 km, the estimate is
blended with 1.0. km_per_kwh is measured over the same fast stretches.
"""
from collections import deque

from openpilot.tavascan_eco.model import BASE_AUX_W, EnergyModel

WINDOW_KM = 60.0
# Replaying drives (2026-12-13/14), learning from town driving or from the
# first 20 km made the 10 km forecast worse than the plain physics: stop-go
# costs more than steady speed, and hills and traffic over a few km are not
# the car. Learning only above V_MIN and trusting it over ~80 km matched the
# physics on short trips and still adapts on long ones.
TRUST_WH = 15000.0
V_MIN = 80 / 3.6
MEASURE_WH = 500.0
SCALE_MIN, SCALE_MAX = 0.6, 1.8
HIST_EVERY_KM = 0.5


class Calibrator:
  def __init__(self, model: EnergyModel | None = None):
    self._shape = model or EnergyModel()
    self.scale = 1.0
    self.km_per_kwh = None        # measured over the window, once it holds MEASURE_WH
    self._hist: deque = deque()   # (km, used_wh, drive_wh, aux_wh), cumulative over fast stretches only
    self._km = self._used_wh = self._drive_wh = self._aux_wh = 0.0
    self._t = None

  def update(self, t: float, v: float, power_w: float | None, aux_w: float = BASE_AUX_W,
             temp_c: float | None = None) -> float:
    dt = 0.0 if self._t is None else min(max(t - self._t, 0.0), 2.0)
    self._t = t
    if power_w is None or v < V_MIN or dt == 0.0:
      return self.scale
    dkm = v * dt / 1000.0
    self._shape.temp_c = temp_c
    self._km += dkm
    self._used_wh += power_w * dt / 3600.0
    self._drive_wh += self._shape.drive_wh_per_km(v) * dkm
    self._aux_wh += aux_w * dt / 3600.0
    if not self._hist or self._km - self._hist[-1][0] >= HIST_EVERY_KM:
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
