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


def test_wh_per_percent_starts_at_what_the_battery_gave():
  # Battery power integrated over 18 drives: 741 +- 24 Wh per SoC % (2026-12-14).
  assert Eco().wh_per_pct == 740.0


def test_wh_per_percent_is_learned_once_the_charge_has_fallen_enough():
  e = Eco()
  e.observe(soc=50.0, used_wh=0.0)
  e.observe(soc=48.0, used_wh=1500.0)
  assert e.wh_per_pct == 740.0          # 2 pp is four half-percent steps: too coarse
  e.observe(soc=46.0, used_wh=2800.0)   # 2800 Wh over 4 pp
  assert e.wh_per_pct == 700.0


def test_fewer_wh_per_percent_tightens_the_range_cap():
  def cap(wh):
    e = Eco()
    e.command("km+50"); e.command("km+50"); e.command("km+50"); e.command("on")
    e.soc = 40.0
    e.wh_per_pct = wh
    return e.tick()["cap"]
  assert cap(600.0) < cap(770.0)


def test_battery_energy_is_integrated_from_power():
  e = Eco()
  for i in range(3600):
    e.sample(float(i), 30.0, 0.0, 20000.0)
  assert abs(e.used_wh - 20000.0) < 10.0


def test_live_points_cover_the_last_minute_without_the_heating():
  e = Eco()
  e.aux_w = 2000.0
  for i in range(120):
    e.sample(float(i), 30.0, 0.0, 20000.0)
  e.tick()
  live = e.view["live"]
  assert 55 <= len(live) <= 61
  kmh, wh_km = live[-1]
  assert kmh == 108
  assert abs(wh_km - 18000.0 / 108.0) < 0.5
  assert e.view["power_kw"] == 20.0


def test_live_points_take_out_the_energy_that_went_into_speed():
  e = Eco()
  e.aux_w = 0.0
  # Accelerating at 1 m/s2 at 30 m/s puts 66 kW into the car's motion, 75 kW from the battery.
  e.sample(0.0, 30.0, 1.0, 95000.0)
  e.tick()
  kmh, wh_km = e.view["live"][-1]
  assert abs(wh_km - 20000.0 / 108.0) < 1.0


def test_no_live_point_when_standing_still():
  e = Eco()
  e.sample(0.0, 0.0, 0.0, 1500.0)
  e.tick()
  assert e.view["live"] == []


def _expected(kmh, km, temp_c=None, aux_w=300.0, wh_per_pct=740.0):
  from openpilot.tavascan_eco.model import EnergyModel
  m = EnergyModel(temp_c=temp_c)
  wh = (m.wh_per_km(kmh / 3.6, aux_w) - m.wh_per_km((kmh - 10) / 3.6, aux_w)) * km
  minutes = (km / (kmh - 10) - km / kmh) * 60
  return wh / 1000, wh / wh_per_pct, minutes


def test_tradeoff_for_10_kmh_slower_over_the_km_left():
  e = Eco()
  e.command("km+50"); e.command("km-20"); e.soc = 60.0; e.temp_c = 0.0; e.aux_w = 2000.0
  e.v_set = 110 / 3.6
  e.tick()
  t = e.view["tradeoff"]
  kwh, pct, minutes = _expected(110, 30, 0.0, 2000.0)
  assert t["kmh"] == 110 and t["km"] == 30 and not t["per100"]
  assert abs(t["kwh"] - kwh) < 0.01 and abs(t["pct"] - pct) < 0.1 and abs(t["min"] - minutes) < 0.1


def test_tradeoff_is_per_100_km_without_a_distance():
  e = Eco()
  e.v_set = 120 / 3.6
  e.tick()
  t = e.view["tradeoff"]
  kwh, _, minutes = _expected(120, 100)
  assert t["per100"] and t["km"] == 100
  assert abs(t["kwh"] - kwh) < 0.01 and abs(t["min"] - minutes) < 0.1


def test_tradeoff_starts_from_the_cap_when_it_is_below_the_set_speed():
  e = Eco()
  e.command("mode_eff"); e.command("eff+1.0"); e.command("on"); e.temp_c = 0.0
  e.v_set = 130 / 3.6
  e.tick()
  assert e.view["tradeoff"]["kmh"] == e.view["cap_kmh"] < 130


def test_no_tradeoff_without_a_set_speed_or_when_slow():
  e = Eco()
  e.tick()
  assert e.view["tradeoff"] is None
  e.v_set = 40 / 3.6
  e.tick()
  assert e.view["tradeoff"] is None
