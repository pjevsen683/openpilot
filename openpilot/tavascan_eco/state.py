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
    self.aux_w = BASE_AUX_W     # W besides driving, from the car
    self.cal = Calibrator()
    self.v_set = None
    self.view = {}

  def km_left(self) -> float:
    return max(self.km_set - (self.km - self.km_at_set), 0.0)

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
              "aux_w": self.aux_w,
              "measured": round(self.cal.km_per_kwh, 1) if self.cal.km_per_kwh else None,
              "cap_kmh": None, "reachable": None, "arrival": None, "allowed_wh_km": None}
      p = None
      if self.mode == "eff":
        p = efficiency_plan(model, self.target, self.aux_w)
      elif self.soc is not None and left > 0:
        p = plan(model, self.soc, left, self.reserve, self.aux_w, self.v_set)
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
