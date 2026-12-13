"""What the phone has set and what the limiter makes of it. Memory only.

Two modes, one active at a time:
  range  cap the speed so the charge reaches km_set with the reserve to spare
  eff    cap the speed so the car does at least `target` km/kWh
"""
import threading
import time

from openpilot.tavascan_eco.calibrate import Calibrator
from openpilot.tavascan_eco.model import BASE_AUX_W, EnergyModel, efficiency_plan, plan

RESERVES = (5, 10, 15, 20)
TARGET_DEFAULT = 3.0
TARGET_MIN, TARGET_MAX = 2.0, 9.0
# Energy-counter Wh per SoC %: 629-736 on four drives (2026-12-13, lowest in
# the cold), not the 770 that 77 kWh implies. Learned per trip once the SoC,
# which comes in half-percent steps, has fallen MIN_DROP_PCT.
WH_PER_PCT_DEFAULT = 700.0
WH_PER_PCT_MIN, WH_PER_PCT_MAX = 500.0, 800.0
MIN_DROP_PCT = 3.0
COUNT_WH = 50.0


class Eco:
  def __init__(self):
    self.lock = threading.Lock()
    self.mode = "range"
    self.active = False
    self.km_set = 0.0
    self.km_at_set = 0.0
    self.reserve = 10
    self.target = TARGET_DEFAULT  # km/kWh, eff mode
    self.km = 0.0               # driven since start, from vEgo
    self.soc = None
    self.wh_per_pct = WH_PER_PCT_DEFAULT
    self._ref = None              # (soc, count) at the first reading of the trip
    self.aux_w = BASE_AUX_W     # W besides driving, from the car
    self.cal = Calibrator()
    self.v_set = None
    self.view = {}

  def km_left(self) -> float:
    return max(self.km_set - (self.km - self.km_at_set), 0.0)

  def observe(self, soc: float, count: float) -> None:
    with self.lock:
      if self._ref is None:
        self._ref = (soc, count)
        return
      soc0, count0 = self._ref
      if soc0 - soc >= MIN_DROP_PCT:
        wh = (count0 - count) * COUNT_WH / (soc0 - soc)
        self.wh_per_pct = min(max(wh, WH_PER_PCT_MIN), WH_PER_PCT_MAX)

  def command(self, a: str) -> None:
    with self.lock:
      if a == "on" and (self.mode == "eff" or self.km_left() > 0):
        self.active = True
      elif a == "off":
        self.active = False
      elif a in ("mode_range", "mode_eff"):
        if a[5:] != self.mode:
          self.mode = a[5:]
          self.active = False
      elif a.startswith("km"):
        step = float(a[2:])
        self.km_set = max(self.km_left() + step, 0.0)
        self.km_at_set = self.km
      elif a.startswith("eff"):
        t = round(self.target + float(a[3:]), 1)
        self.target = min(max(t, TARGET_MIN), TARGET_MAX)
      elif a.startswith("reserve"):
        r = int(a[7:])
        if r in RESERVES:
          self.reserve = r

  def tick(self) -> dict:
    with self.lock:
      left = self.km_left()
      model = EnergyModel(scale=self.cal.scale)
      view = {"mode": self.mode, "active": self.active, "km_left": round(left, 1), "reserve": self.reserve,
              "target": self.target, "soc": self.soc, "scale": round(self.cal.scale, 2),
              "aux_w": self.aux_w, "wh_per_pct": round(self.wh_per_pct),
              "measured": round(self.cal.km_per_kwh, 1) if self.cal.km_per_kwh else None,
              "cap_kmh": None, "reachable": None, "arrival": None, "allowed_wh_km": None}
      p = None
      if self.mode == "eff":
        p = efficiency_plan(model, self.target, self.aux_w)
      elif self.soc is not None and left > 0:
        p = plan(model, self.soc, left, self.reserve, self.aux_w, self.v_set, self.wh_per_pct)
        view["arrival"] = round(p.arrival_pct_at_set, 1) if p.arrival_pct_at_set is not None else None
      if p is not None:
        view.update(cap_kmh=round(p.cap * 3.6) if p.cap else None, reachable=p.reachable,
                    allowed_wh_km=round(p.allowed_wh_km))
      if self.mode == "range" and self.active and left <= 0:
        self.active = False       # arrived
      view["active"] = self.active
      self.view = view
      cap = p.cap if p is not None else None
      return {"t": time.time(), "cap": cap if self.active else None}
