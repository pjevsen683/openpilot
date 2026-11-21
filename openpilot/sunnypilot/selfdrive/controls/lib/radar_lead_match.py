"""Keeps a radar lead the camera has found but misjudges the distance to.

radard only uses a radar target for the lead when its distance is within 25 %
(at least 5 m) of the camera's estimate. Otherwise it drives on the camera's
own distance, which can be far off. On the Tavascan (2026-11-20):

- 07:30-07:36, for six minutes: the camera put a car 40-47 m ahead at
  76-83 km/h, while the radar held it steadily at 57-66 m and 84-85 km/h,
  straight ahead. The radar was dropped and the car hunted 82-89 km/h.
- 15:25 in low sun: the camera put the lead at 81-97 m against the radar's
  58-64 m, about one sample in three. On the camera's distance the car closes
  in on a lead that is nearer than it thinks.

A radar target that sits where the camera says the lead is sideways, moves
at its speed and lies within a factor of the camera's distance is the same
car, and its distance is the better one.
"""

LAT_M = 1.0        # sideways, against the camera's lead
SPEED_MS = 3.0     # about 11 km/h
DIST_FACTOR = 1.6  # the radar distance may be this many times nearer or further


def confirms_camera_lead(track_d: float, track_y: float, track_v: float,
                         cam_d: float, cam_y: float, cam_v: float) -> bool:
  """Distances in m ahead of the radar, y in m (radard's yRel sign), speeds in m/s over ground."""
  if cam_d <= 0.0 or track_d <= 0.0:
    return False
  return (abs(track_y - cam_y) < LAT_M and abs(track_v - cam_v) < SPEED_MS and
          cam_d / DIST_FACTOR <= track_d <= cam_d * DIST_FACTOR)
