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


def test_efficiency_mode_defaults_to_3_and_needs_no_distance():
  e = Eco()
  e.command("mode_eff")
  assert e.mode == "eff" and e.target == 3.0
  e.command("on")
  assert e.active
  e.soc = 50.0
  e.command("eff+0.5"); e.command("eff+0.5"); e.command("eff+0.5"); e.command("eff+0.1")
  assert abs(e.target - 4.6) < 1e-9
  assert e.tick()["cap"] is not None
  assert e.active          # no arrival in this mode


def test_efficiency_target_is_clamped():
  e = Eco()
  for _ in range(20):
    e.command("eff-0.5")
  assert e.target == 2.0


def test_switching_mode_switches_off():
  e = Eco()
  e.command("mode_eff"); e.command("on")
  e.command("mode_range")
  assert e.mode == "range" and not e.active


def test_starts_off_in_range_mode():
  e = Eco()
  assert e.mode == "range" and not e.active and e.tick()["cap"] is None


def test_the_cap_uses_the_measured_aux_power_not_the_climate_budget():
  e = Eco()
  e.command("mode_eff"); e.command("eff+2.0"); e.command("on")  # 5.0 km/kWh
  e.aux_w = 3300.0
  low = e.tick()["cap"]
  e.aux_w = 1700.0
  high = e.tick()["cap"]
  assert low is not None and high is not None and high > low
  assert e.view["aux_w"] == 1700.0


def test_aux_power_starts_at_the_base_load():
  from openpilot.tavascan_eco.model import BASE_AUX_W
  assert Eco().aux_w == BASE_AUX_W


def test_wh_per_percent_starts_below_the_nameplate():
  # The energy counter fell 629-736 Wh per SoC % on four drives (2026-12-13),
  # not the 770 that 77 kWh implies.
  assert Eco().wh_per_pct == 700.0


def test_wh_per_percent_is_learned_once_the_charge_has_fallen_enough():
  e = Eco()
  e.observe(soc=50.0, count=540)
  e.observe(soc=48.0, count=515)
  assert e.wh_per_pct == 700.0          # 2 pp is four half-percent steps: too coarse
  e.observe(soc=46.0, count=490)       # 2500 Wh over 4 pp
  assert e.wh_per_pct == 625.0


def test_fewer_wh_per_percent_tightens_the_range_cap():
  def cap(wh):
    e = Eco()
    e.command("km+50"); e.command("km+50"); e.command("km+50"); e.command("on")
    e.soc = 40.0
    e.wh_per_pct = wh
    return e.tick()["cap"]
  assert cap(600.0) < cap(770.0)
