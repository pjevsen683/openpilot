"""Applies the economy limiter's speed cap (tavascan_eco) to the set speed.

The limiter writes {"t": wall time, "cap": m/s or null} to CAP_PATH once a
second while it runs. A cap older than STALE_S is ignored, so when the limiter
stops, crashes or is switched off the car is back on the driver's set speed
within a few seconds. Like the undertake guard it only ever lowers the set
speed; the gas pedal overrides it as always.
"""
import json
import time

CAP_PATH = "/dev/shm/tavascan_eco.json"
STALE_S = 3.0
READ_EVERY_S = 1.0


class EcoCap:
  def __init__(self, path: str = CAP_PATH):
    self._path = path
    self._blob = None
    self._read_at = None

  def apply(self, v_cruise: float, now: float | None = None) -> float:
    now = time.time() if now is None else now
    if self._read_at is None or now - self._read_at >= READ_EVERY_S:
      self._read_at = now
      try:
        with open(self._path) as f:
          self._blob = json.load(f)
      except (OSError, ValueError):
        self._blob = None
    b = self._blob
    if not isinstance(b, dict) or not isinstance(b.get("cap"), (int, float)) or not isinstance(b.get("t"), (int, float)):
      return v_cruise
    if now - b["t"] > STALE_S:
      return v_cruise
    return min(v_cruise, float(b["cap"]))
