"""The cars the radar sees, sorted into lanes for the instrument cluster.

With openpilot in charge of longitudinal control the car's radar no longer
fills Strukturen_01, the message the cluster draws the cars around us from, and
opendbc sent it empty: the cluster showed only the lead from ACC_19. The stock
radar fills it with up to two cars in our lane, two in the lane to the left and
two to the right, nearest first, each with its distance, lateral offset
(positive left) and relative speed. A stock drive on 2026-12-06 confirmed the
layout: the nearest car in our lane matched radard's lead within 1.5 m.

Here the same six slots are filled from radarTracks, measured from the model's
path so a car ahead in a bend stays in our lane (undertake_rules.along_path).
It is shown on the cluster only; nothing here reaches the controls.
"""
SAME_HALF_M = 1.8        # |y| below this is our lane
NEXT_OUTER_M = 5.4       # out to here is the next lane
MAX_D_M = 170.0          # the message tops out near 172 m
STANDING_MS = 2.0        # a track slower than this is clutter...
MOVING_EGO_MS = 8.0      # ...while we are moving faster than this
STALE_S = 0.5

SLOT_ORDER = (("same", 0), ("left", 0), ("right", 0), ("same", 1), ("left", 1), ("right", 1))
EMPTY = [0.0] * 24


def pick(points: list, v_ego: float) -> list:
  """Flat list of six (objectId, dRel, yRel positive left, vRel) slots, in the
  order Strukturen_01 holds them. Points are in the y-positive-right frame."""
  lanes = {"same": [], "left": [], "right": []}
  for p in points:
    if not 0.0 < p["d"] < MAX_D_M:
      continue
    if v_ego > MOVING_EGO_MS and abs(p["v_abs"]) < STANDING_MS:
      continue
    y = p["y"]
    if abs(y) < SAME_HALF_M:
      lanes["same"].append(p)
    elif -NEXT_OUTER_M < y <= -SAME_HALF_M:
      lanes["left"].append(p)
    elif SAME_HALF_M <= y < NEXT_OUTER_M:
      lanes["right"].append(p)
  for lane in lanes.values():
    lane.sort(key=lambda p: p["d"])
  out = []
  for lane, n in SLOT_ORDER:
    if n < len(lanes[lane]):
      p = lanes[lane][n]
      out += [float(p["id"] % 63 + 1), float(p["d"]), float(-p["y"]), float(p["v_rel"])]
    else:
      out += [0.0, 0.0, 0.0, 0.0]
  return out


class ClusterObjects:
  """Recomputes when radarTracks arrives (20 Hz); controlsd asks at 100 Hz."""
  def __init__(self):
    from openpilot.cereal import messaging
    self._sm = messaging.SubMaster(["radarTracks"])
    self._out = EMPTY
    self._t = 0.0

  def update(self, model, v_ego: float, now: float) -> list:
    from openpilot.sunnypilot.selfdrive.controls.lib import undertake_rules
    self._sm.update(0)
    if self._sm.updated["radarTracks"]:
      points = undertake_rules.radar_points(self._sm["radarTracks"], v_ego)
      try:
        points = undertake_rules.along_path(points, model.position.x, model.position.y)
      except AttributeError:
        pass
      self._out = pick(points, v_ego)
      self._t = now
    return self._out if now - self._t <= STALE_S else EMPTY
