from openpilot.tavascan_eco.state import Eco


def test_km_count_down_as_we_drive():
  e = Eco()
  e.command("km+50"); e.command("km+10")
  assert e.km_left() == 60
  e.km += 12.5
  assert abs(e.km_left() - 47.5) < 1e-9
  e.command("km-10")
  assert abs(e.km_left() - 37.5) < 1e-9


def test_cannot_switch_on_without_a_distance():
  e = Eco()
  e.command("on")
  assert not e.active
  e.command("km+10"); e.command("on")
  assert e.active


def test_no_cap_until_the_charge_is_known_and_none_when_off():
  e = Eco()
  e.command("km+50"); e.command("km+50"); e.command("km+50"); e.command("km+50"); e.command("on")
  assert e.tick()["cap"] is None
  e.soc = 50.0
  assert e.tick()["cap"] is not None
  e.command("off")
  assert e.tick()["cap"] is None


def test_switches_itself_off_on_arrival():
  e = Eco()
  e.command("km+10"); e.command("on"); e.soc = 20.0
  e.km += 10.0
  assert e.tick()["cap"] is None and not e.active


def test_only_listed_reserves():
  e = Eco()
  e.command("reserve20"); assert e.reserve == 20
  e.command("reserve3"); assert e.reserve == 20
