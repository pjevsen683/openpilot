import json

from openpilot.sunnypilot.selfdrive.controls.lib.eco_cap import EcoCap


def write(path, blob):
  path.write_text(json.dumps(blob))


def test_no_file_no_cap(tmp_path):
  c = EcoCap(str(tmp_path / "eco.json"))
  assert c.apply(30.0, now=100.0) == 30.0


def test_a_fresh_cap_lowers_the_set_speed_only(tmp_path):
  p = tmp_path / "eco.json"
  write(p, {"t": 100.0, "cap": 25.0})
  c = EcoCap(str(p))
  assert c.apply(30.0, now=100.5) == 25.0
  assert c.apply(20.0, now=100.6) == 20.0


def test_a_stale_cap_is_ignored(tmp_path):
  p = tmp_path / "eco.json"
  write(p, {"t": 100.0, "cap": 25.0})
  c = EcoCap(str(p))
  assert c.apply(30.0, now=110.0) == 30.0


def test_a_broken_file_is_ignored(tmp_path):
  p = tmp_path / "eco.json"
  p.write_text("{not json")
  assert EcoCap(str(p)).apply(30.0, now=1.0) == 30.0
