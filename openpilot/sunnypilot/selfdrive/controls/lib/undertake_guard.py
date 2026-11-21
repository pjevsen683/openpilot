#!/usr/bin/env python3
"""Keeps us from passing a slower car in the left lane on its right.

Undertaking is illegal in Denmark. The car's own Travel Assist holds back behind
a slower car in the left lane; openpilot does not, because its planner only
sees vehicles in our own lane.

The decision itself is undertake_rules.undertake. That rule ran in shadow mode
on the live page from 2026-10-07 to 2026-10-13 before this module wired it into
the planner; it moved to undertake_rules.py unchanged when the page went.

DESIGN
  * Off unless the UndertakeGuard parameter is set. Read once a second, so it
    can be switched off mid-drive.
  * Only ever CAPS the desired speed. It never raises it, and it never brakes
    on its own: the cap goes through the ordinary cruise acceleration limits.
  * Only above 40 km/h, and the cap never goes below 40 km/h, so it cannot
    touch stopping, pulling away or stop-and-go traffic. (70 km/h until
    2026-10-21.)
  * It settles one second behind the left-lane car, so a car that stays out
    there is followed rather than slowly passed on the inside.
  * The rule must hold for ENGAGE_S before the cap applies, so a radar track
    that flickers for a frame cannot make the car dip. Once the left lane
    clears, the last cap is kept for RELEASE_S before it is let go.
"""
from openpilot.cereal import messaging
from openpilot.common.params import Params
from openpilot.sunnypilot.selfdrive.controls.lib import undertake_rules

ENGAGE_S = 1.0
# A car that is already almost beside us when the rule first fires is too late
# to hold back for: dropping back behind it would mean braking hard on a
# motorway. In a replay, one that appeared 3-7 m ahead while we closed at
# 23 km/h would have asked for 24 km/h off. Below this time gap the rule may
# keep a cap it already holds, but may not start one.
MIN_START_GAP_S = 0.5
RELEASE_S = 2.0
# The raw cap jumps whenever the left-lane target changes (a new car appears
# close, the next one is a little slower). Behind a stream of cars at
# 99-105 km/h on 2026-10-19 that made 58 accel/brake reversals in 100 s;
# a 2 s low-pass brings it to 24 and the hardest braking from -0.96 to
# -0.57 m/s2. The 1 s gap leaves room for the lag.
CAP_FILTER_S = 2.0
# radarTracks arrives at 20 Hz; older than this and we act as if it is empty.
RADAR_STALE_S = 0.5
PARAM_PERIOD_S = 1.0
# Track speeds are differenced over this long to get each car's own accel.
ACCEL_WINDOW_S = 1.0


class UndertakeGuard:
  def __init__(self, params=None):
    self._params = params or Params()
    self.enabled = False
    self._sm = None
    self._param_age = PARAM_PERIOD_S
    self._radar_age = RADAR_STALE_S
    self._points: list = []
    self._t = 0.0
    self._hist: dict[int, tuple[float, float]] = {}   # track id -> (time, v_abs) about ACCEL_WINDOW_S ago
    self._on_s = 0.0
    self._off_s = 0.0
    self.cap: float | None = None   # m/s, or None when not capping
    self._raw_cap: float | None = None
    self.why = ""

  def _read_param(self, dt: float) -> None:
    self._param_age += dt
    if self._param_age < PARAM_PERIOD_S:
      return
    self._param_age = 0.0
    self.enabled = self._params.get_bool("UndertakeGuard")
    if self.enabled and self._sm is None:
      self._sm = messaging.SubMaster(["radarTracks"])

  def _reset(self) -> None:
    self._points = []
    self._on_s = self._off_s = 0.0
    self.cap = None
    self._raw_cap = None
    self.why = ""

  def _add_accel(self) -> None:
    """Each point's own acceleration, from its speed ACCEL_WINDOW_S ago."""
    seen = set()
    for p in self._points:
      seen.add(p["id"])
      old = self._hist.get(p["id"])
      if old is None or self._t - old[0] > 2 * ACCEL_WINDOW_S:
        self._hist[p["id"]] = (self._t, p["v_abs"])
        continue
      if self._t - old[0] >= 0.5 * ACCEL_WINDOW_S:
        p["a_abs"] = (p["v_abs"] - old[1]) / (self._t - old[0])
      if self._t - old[0] >= ACCEL_WINDOW_S:
        self._hist[p["id"]] = (self._t, p["v_abs"])
    for k in [k for k in self._hist if k not in seen]:
      del self._hist[k]

  def update(self, sm, v_ego: float, v_cruise: float, dt: float) -> None:
    """Called every planner tick with the planner's SubMaster and set speed."""
    self._read_param(dt)
    if not self.enabled:
      self._reset()
      return

    self._t += dt
    self._sm.update(0)
    if self._sm.updated["radarTracks"]:
      self._points = undertake_rules.radar_points(self._sm["radarTracks"], v_ego)
      self._radar_age = 0.0
      self._add_accel()
    else:
      self._radar_age += dt
      if self._radar_age > RADAR_STALE_S:
        self._points = []

    md = sm["modelV2"]
    lanes = undertake_rules.lane_position(md.laneLineProbs, md.roadEdges)
    points = undertake_rules.along_path(self._points, md.position.x, md.position.y)
    rule = undertake_rules.undertake(points, v_ego, lanes["rightmost"], v_cruise)

    if rule["active"] and self.cap is None and rule["target"]["d"] < MIN_START_GAP_S * v_ego:
      rule = {**rule, "active": False}

    if rule["active"]:
      self._on_s += dt
      self._off_s = 0.0
      if self._on_s >= ENGAGE_S:
        self._raw_cap = rule["cap"]
        self.why = rule["why"]
    else:
      self._on_s = 0.0
      if self.cap is not None:
        self._off_s += dt
        if self._off_s >= RELEASE_S:
          self.cap = None
          self._raw_cap = None
          self.why = ""

    if self._raw_cap is not None:
      if self.cap is None:
        self.cap = self._raw_cap
      else:
        self.cap += (self._raw_cap - self.cap) * min(1.0, dt / CAP_FILTER_S)

  def apply(self, v_cruise: float) -> float:
    """Lowers the desired speed to the cap. Never raises it."""
    if self.cap is None:
      return v_cruise
    return min(v_cruise, self.cap)
