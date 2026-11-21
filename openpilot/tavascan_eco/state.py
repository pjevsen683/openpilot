"""What the phone has set and what the limiter makes of it. Memory only."""
import threading
import time

from openpilot.tavascan_eco.calibrate import Calibrator
from openpilot.tavascan_eco.model import EnergyModel, plan

RESERVES = (5, 10, 15, 20)


class Eco:
  def __init__(self):
    self.lock = threading.Lock()
    self.active = False
    self.km_set = 0.0
    self.km_at_set = 0.0
    self.reserve = 10
    self.km = 0.0               # driven since start, from vEgo
    self.soc = None
    self.climate_w = 0.0
    self.cal = Calibrator()
    self.v_set = None
    self.view = {}

  def km_left(self) -> float:
    return max(self.km_set - (self.km - self.km_at_set), 0.0)

  def command(self, a: str) -> None:
    with self.lock:
      if a == "on" and self.km_left() > 0:
        self.active = True
      elif a == "off":
        self.active = False
      elif a.startswith("km"):
        step = float(a[2:])
        self.km_set = max(self.km_left() + step, 0.0)
        self.km_at_set = self.km
      elif a.startswith("reserve"):
        r = int(a[7:])
        if r in RESERVES:
          self.reserve = r

  def tick(self) -> dict:
    with self.lock:
      left = self.km_left()
      view = {"active": self.active, "km_left": round(left, 1), "reserve": self.reserve,
              "soc": self.soc, "scale": round(self.cal.scale, 2), "climate_w": self.climate_w,
              "cap_kmh": None, "reachable": None, "arrival": None, "allowed_wh_km": None}
      cap = None
      if self.soc is not None and left > 0:
        p = plan(EnergyModel(scale=self.cal.scale), self.soc, left, self.reserve, self.climate_w, self.v_set)
        view.update(cap_kmh=round(p.cap * 3.6) if p.cap else None, reachable=p.reachable,
                    arrival=round(p.arrival_pct_at_set, 1) if p.arrival_pct_at_set is not None else None,
                    allowed_wh_km=round(p.allowed_wh_km))
        cap = p.cap
      if self.active and left <= 0:
        self.active = False       # arrived
      view["active"] = self.active
      self.view = view
      return {"t": time.time(), "cap": cap if self.active else None}
