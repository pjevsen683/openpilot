"""What the phone has set and what the limiter makes of it. Memory only.

Two modes, one active at a time:
  range  cap the speed so the charge reaches km_set with the reserve to spare
  eff    cap the speed so the car does at least `target` km/kWh
"""
import threading
import time
from collections import deque

from openpilot.tavascan_eco.calibrate import Calibrator
from openpilot.tavascan_eco.model import BASE_AUX_W, EnergyModel, efficiency_plan, plan

RESERVES = (5, 10, 15, 20)
TARGET_DEFAULT = 3.0
TARGET_MIN, TARGET_MAX = 2.0, 9.0
# Battery energy per SoC %: 741 +- 24 Wh over 18 drives (2026-12-14, power
# integrated), not the 770 that 77 kWh implies. Learned per trip once the SoC,
# which comes in half-percent steps, has fallen MIN_DROP_PCT.
WH_PER_PCT_DEFAULT = 740.0
WH_PER_PCT_MIN, WH_PER_PCT_MAX = 600.0, 850.0
MIN_DROP_PCT = 3.0
# Live points for the phone: the last LIVE_S seconds, each the battery power
# less the aux and less what went into speed (carState aEgo; hills are left
# in), per km. MASS and ETA as in the model's physics.
LIVE_S = 60.0
LIVE_V_MIN = 5.0
MASS_KG = 2200.0
ETA = 0.88
# The trade-off on the phone: what TRADE_KMH slower saves over the km left (or
# per 100 km without a distance), from the speed we would drive at.
TRADE_KMH = 10.0
TRADE_MIN_KMH = 50.0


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
    self._ref = None              # (soc, used_wh) at the first reading of the trip
    self.aux_w = BASE_AUX_W     # W besides driving, from the car
    self.power_w = None         # battery, latest reading
    self.temp_c = None          # outside
    self.used_wh = 0.0          # battery energy since start, integrated from power_w
    self._t = None
    self._live: deque = deque()   # (t, km/h, drive Wh/km)
    self.cal = Calibrator()
    self.v_set = None
    self.view = {}

  def km_left(self) -> float:
    return max(self.km_set - (self.km - self.km_at_set), 0.0)

  def observe(self, soc: float, used_wh: float) -> None:
    with self.lock:
      if self._ref is None:
        self._ref = (soc, used_wh)
        return
      soc0, used0 = self._ref
      if soc0 - soc >= MIN_DROP_PCT:
        wh = (used_wh - used0) / (soc0 - soc)
        self.wh_per_pct = min(max(wh, WH_PER_PCT_MIN), WH_PER_PCT_MAX)

  def sample(self, t: float, v: float, a: float, power_w: float | None) -> None:
    """One reading a second: integrates the energy and keeps the live points."""
    with self.lock:
      dt = 0.0 if self._t is None else min(max(t - self._t, 0.0), 2.0)
      self._t = t
      self.power_w = power_w
      if power_w is None:
        return
      self.used_wh += power_w * dt / 3600.0
      if v >= LIVE_V_MIN:
        inertia = MASS_KG * a * v
        inertia = inertia / ETA if inertia > 0 else inertia * ETA
        drive_w = power_w - self.aux_w - inertia
        self._live.append((t, v * 3.6, drive_w / (v * 3.6)))
      while self._live and t - self._live[0][0] > LIVE_S:
        self._live.popleft()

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

  def _tradeoff(self, model: EnergyModel, cap_kmh: float | None, left: float) -> dict | None:
    if self.v_set is None:
      return None
    kmh = self.v_set * 3.6
    if cap_kmh is not None:
      kmh = min(kmh, cap_kmh)
    kmh = round(kmh)
    if kmh < TRADE_MIN_KMH:
      return None
    per100 = not (self.mode == "range" and left > 0)
    km = 100.0 if per100 else left
    slow = kmh - TRADE_KMH
    wh = (model.wh_per_km(kmh / 3.6, self.aux_w) - model.wh_per_km(slow / 3.6, self.aux_w)) * km
    minutes = (km / slow - km / kmh) * 60.0
    return {"kmh": kmh, "km": round(km), "per100": per100, "kwh": round(wh / 1000.0, 2),
            "pct": round(wh / self.wh_per_pct, 1), "min": round(minutes, 1)}

  def tick(self) -> dict:
    with self.lock:
      left = self.km_left()
      model = EnergyModel(scale=self.cal.scale, temp_c=self.temp_c)
      view = {"mode": self.mode, "active": self.active, "km_left": round(left, 1), "reserve": self.reserve,
              "target": self.target, "soc": self.soc, "scale": round(self.cal.scale, 2),
              "aux_w": self.aux_w, "wh_per_pct": round(self.wh_per_pct),
              "measured": round(self.cal.km_per_kwh, 1) if self.cal.km_per_kwh else None,
              "power_kw": round(self.power_w / 1000.0, 1) if self.power_w is not None else None,
              "temp_c": self.temp_c,
              "line": [round(model.scale * model.drive_wh_per_km(0.0), 1), round(model.scale * model.drag, 4)],
              "live": [[round(k), round(w)] for _, k, w in self._live],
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
      view["tradeoff"] = self._tradeoff(model, view["cap_kmh"] if self.active else None, left)
      if self.mode == "range" and self.active and left <= 0:
        self.active = False       # arrived
      view["active"] = self.active
      self.view = view
      cap = p.cap if p is not None else None
      return {"t": time.time(), "cap": cap if self.active else None}
