#!/usr/bin/env python3
"""Economy limiter: caps the set speed so we arrive with charge to spare.

Set from the phone on http://<comma>:8088 with a few big buttons. Two modes:
range (the km to go and the reserve to arrive with) and efficiency (a least
km/kWh, 3.0 unless changed), plus on and off; it starts off. The km count down with the distance
driven. The page shows the speed the charge allows and the charge we would
arrive with at the set speed, and warns when even FLOOR would not get us there.

Runs onroad only and keeps everything in memory, so the settings are gone after
parking, as wanted. The cap reaches the planner through CAP_PATH in /dev/shm;
the planner ignores it when it is older than a few seconds, so if this process
dies the cap goes with it (eco_cap.py).

CAN is read for half a second every SAMPLE_EVERY_S, not continuously: the SoC,
the energy counter and the climate power change slowly, and parsing the whole
CAN stream in Python would load the device while driving.
"""
import json
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

from openpilot.cereal import messaging
from openpilot.common.realtime import Ratekeeper
from openpilot.common.swaglog import cloudlog
from openpilot.tavascan_eco.state import Eco
from openpilot.tavascan_soc.main import sample

PORT = int(os.getenv("TAVASCAN_ECO_PORT", "8088"))
CAP_PATH = "/dev/shm/tavascan_eco.json"
PAGE = os.path.join(os.path.dirname(__file__), "page.html")
SAMPLE_EVERY_S = 10.0
SAMPLE_S = 0.5


def serve(eco: Eco) -> None:
  class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
      pass

    def _send(self, code, body, ctype):
      self.send_response(code)
      self.send_header("Content-Type", ctype)
      self.send_header("Content-Length", str(len(body)))
      self.send_header("Cache-Control", "no-store")
      self.end_headers()
      self.wfile.write(body)

    def do_GET(self):
      u = urlparse(self.path)
      if u.path == "/state.json":
        with eco.lock:
          self._send(200, json.dumps(eco.view).encode(), "application/json")
      elif u.path == "/cmd":
        eco.command(parse_qs(u.query).get("a", [""])[0])
        self._send(200, b"ok", "text/plain")
      elif u.path in ("/", "/index.html"):
        with open(PAGE, "rb") as f:
          self._send(200, f.read(), "text/html; charset=utf-8")
      else:
        self._send(404, b"not found", "text/plain")

  class Server(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True

  for _ in range(30):
    try:
      Server(("0.0.0.0", PORT), Handler).serve_forever()
      return
    except OSError:
      time.sleep(2.0)


def write_cap(blob: dict) -> None:
  tmp = CAP_PATH + ".tmp"
  with open(tmp, "w") as f:
    json.dump(blob, f)
  os.replace(tmp, CAP_PATH)


def main():
  eco = Eco()
  threading.Thread(target=serve, args=(eco,), daemon=True).start()
  sm = messaging.SubMaster(["carState"])
  rk = Ratekeeper(1.0, print_delay_threshold=None)
  last_sample = 0.0
  count = None
  t_prev = time.monotonic()
  while True:
    sm.update(0)
    now = time.monotonic()
    v = sm["carState"].vEgo if sm.seen["carState"] else 0.0
    with eco.lock:
      eco.km += max(v, 0.0) * (now - t_prev) / 1000.0
      vc = sm["carState"].vCruise if sm.seen["carState"] else 0.0
      eco.v_set = vc / 3.6 if 0 < vc < 250 else None
    t_prev = now
    if now - last_sample >= SAMPLE_EVERY_S:
      last_sample = now
      try:
        sock = messaging.sub_sock("can", timeout=100)
        _, sig = sample(sock, SAMPLE_S)
        del sock
        with eco.lock:
          if "soc_pct" in sig:
            eco.soc = sig["soc_pct"]
          if "aux_w" in sig:
            eco.aux_w = sig["aux_w"]
        count = sig.get("energy_raw")
        if count is not None and "soc_pct" in sig:
          eco.observe(sig["soc_pct"], count)
      except Exception:
        cloudlog.exception("tavascan_eco: CAN sample failed")
    else:
      count = None
    with eco.lock:
      eco.cal.update(now, v, count, eco.aux_w)
    try:
      write_cap(eco.tick())
    except OSError:
      pass
    rk.keep_time()


if __name__ == "__main__":
  main()
