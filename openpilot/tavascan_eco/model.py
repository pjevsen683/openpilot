"""How fast we can drive and still arrive with charge to spare.

Driving energy per km is rolling resistance, the same at any speed, plus air
drag, which grows with the square of speed. Heating, ventilation and the car's
electronics draw power by the second, so per km they cost more the slower we go.

    Wh/km = scale * (ROLL + TEMP_K * (TEMP_REF - T) + DRAG * v^2) + aux W / v

aux W is everything besides driving (heating, 12 V, the DC/DC) as the car
reports it; BASE_AUX_W stands in until the first reading.

The cold costs extra beyond the heating: about TEMP_K Wh/km per degree below
TEMP_REF at every speed (cold tyres and gear oil, denser air, wet roads), so it
sits with the rolling term. Fitted on 71 drives at -1..20 C on 2026-12-14; it
took the 10 km forecast's bias from -5 % to 0 %.

Hills, wind and tyres change the level a lot but hardly the shape:
air drag is v^2 whatever the weather. So the shape is fixed here and the level,
`scale`, is learned while driving from what the battery actually gives (see
calibrate.py). A trip that turns out thirstier than expected tightens the cap
within a few km; one that goes better loosens it.
"""
from dataclasses import dataclass

BATTERY_WH = 77000.0       # usable, Tavascan VZ
# Physics starting point, before any fit: 2.2 t at Crr 0.009 is 54 Wh/km of
# rolling, CdA 0.68 m^2 is 0.12 Wh/km per (m/s)^2 of drag, both through an
# 88 % drivetrain.
ROLL_WH_KM = 61.0
DRAG_WH_KM = 0.134         # per (m/s)^2
TEMP_K = 1.5               # Wh/km per degree C
TEMP_REF_C = 15.0          # the physics above holds here
TEMP_MIN_C, TEMP_MAX_C = -20.0, 30.0
BASE_AUX_W = 300.0         # only until the car's own aux figure arrives
KMH = 1 / 3.6
FLOOR = 80 * KMH           # never cap below this; warn instead
CEILING = 150 * KMH        # no cap needed above this
STEP = 1 * KMH


@dataclass
class EnergyModel:
  roll: float = ROLL_WH_KM
  drag: float = DRAG_WH_KM
  scale: float = 1.0
  temp_c: float | None = None  # outside; None is TEMP_REF_C

  def drive_wh_per_km(self, v: float) -> float:
    """The driving part at scale 1: what the physics expects at this temperature."""
    t = TEMP_REF_C if self.temp_c is None else min(max(self.temp_c, TEMP_MIN_C), TEMP_MAX_C)
    return self.roll + TEMP_K * (TEMP_REF_C - t) + self.drag * v * v

  def wh_per_km(self, v: float, aux_w: float = BASE_AUX_W) -> float:
    v = max(v, 1.0)
    return self.scale * self.drive_wh_per_km(v) + aux_w / v / 3.6


@dataclass
class Plan:
  cap: float | None            # m/s, None when no cap is needed
  reachable: bool              # false: even at FLOOR we arrive under the reserve
  allowed_wh_km: float
  arrival_pct_at_set: float | None  # SoC on arrival at the set speed


def plan(model: EnergyModel, soc_pct: float, km_left: float, reserve_pct: float,
         aux_w: float = BASE_AUX_W, v_set: float | None = None,
         wh_per_pct: float = BATTERY_WH / 100.0) -> Plan:
  usable_wh = (soc_pct - reserve_pct) * wh_per_pct
  km = max(km_left, 0.1)
  allowed = usable_wh / km
  arrival = None
  if v_set:
    arrival = soc_pct - model.wh_per_km(v_set, aux_w) * km / wh_per_pct
  return _cap_for(model, allowed, aux_w, arrival)


def efficiency_plan(model: EnergyModel, km_per_kwh: float, aux_w: float = BASE_AUX_W) -> Plan:
  """The highest speed at which the model expects at least km_per_kwh."""
  return _cap_for(model, 1000.0 / km_per_kwh, aux_w, None)


def _cap_for(model: EnergyModel, allowed: float, aux_w: float, arrival: float | None) -> Plan:
  if model.wh_per_km(CEILING, aux_w) <= allowed:
    return Plan(None, True, allowed, arrival)
  if model.wh_per_km(FLOOR, aux_w) > allowed:
    return Plan(FLOOR, False, allowed, arrival)
  v = FLOOR
  while v + STEP <= CEILING and model.wh_per_km(v + STEP, aux_w) <= allowed:
    v += STEP
  return Plan(v, True, allowed, arrival)
