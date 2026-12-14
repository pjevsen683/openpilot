from openpilot.tavascan_eco.model import EnergyModel, Plan, plan

KMH = 1 / 3.6


def test_consumption_rises_with_speed():
  m = EnergyModel()
  assert m.wh_per_km(80 * KMH) < m.wh_per_km(100 * KMH) < m.wh_per_km(130 * KMH)


def test_heating_costs_more_per_km_at_low_speed():
  m = EnergyModel()
  extra_slow = m.wh_per_km(50 * KMH, aux_w=2000) - m.wh_per_km(50 * KMH)
  extra_fast = m.wh_per_km(120 * KMH, aux_w=2000) - m.wh_per_km(120 * KMH)
  assert extra_slow > extra_fast > 0


def test_plenty_of_charge_sets_no_cap():
  p = plan(EnergyModel(), soc_pct=90, km_left=50, reserve_pct=10)
  assert p.cap is None and p.reachable


def test_just_enough_charge_caps_the_speed():
  m = EnergyModel()
  # 200 km on 50 %: 38.5 kWh minus 10 % reserve = 30.8 kWh, 154 Wh/km
  p = plan(m, soc_pct=50, km_left=200, reserve_pct=10)
  assert p.reachable and p.cap is not None
  assert m.wh_per_km(p.cap) <= 154
  assert m.wh_per_km(p.cap + 1 * KMH) > 154


def test_too_little_charge_warns_and_holds_the_floor():
  p = plan(EnergyModel(), soc_pct=15, km_left=200, reserve_pct=10)
  assert not p.reachable
  assert abs(p.cap - 80 * KMH) < 1e-6


def test_a_thirstier_trip_than_expected_tightens_the_cap():
  base = plan(EnergyModel(), soc_pct=50, km_left=200, reserve_pct=10)
  cold = plan(EnergyModel(scale=1.1), soc_pct=50, km_left=200, reserve_pct=10)
  assert cold.cap < base.cap


def test_arrival_charge_at_the_set_speed():
  p = plan(EnergyModel(), soc_pct=40, km_left=200, reserve_pct=10, v_set=110 * KMH)
  assert p.arrival_pct_at_set < 10
  p = plan(EnergyModel(), soc_pct=90, km_left=50, reserve_pct=10, v_set=110 * KMH)
  assert 70 < p.arrival_pct_at_set < 90


def test_efficiency_target_caps_where_the_model_meets_it():
  from openpilot.tavascan_eco.model import efficiency_plan
  m = EnergyModel()
  p = efficiency_plan(m, km_per_kwh=6.0)
  assert p.reachable and p.cap is not None
  assert 1000 / m.wh_per_km(p.cap) >= 6.0
  assert 1000 / m.wh_per_km(p.cap + 1 * KMH) < 6.0


def test_low_efficiency_target_sets_no_cap():
  from openpilot.tavascan_eco.model import efficiency_plan
  assert efficiency_plan(EnergyModel(), km_per_kwh=3.0).cap is None


def test_unreachable_efficiency_warns_and_holds_the_floor():
  from openpilot.tavascan_eco.model import efficiency_plan
  p = efficiency_plan(EnergyModel(), km_per_kwh=12.0)
  assert not p.reachable and abs(p.cap - 80 * KMH) < 1e-6


def test_aux_power_is_the_total_with_nothing_added():
  # The car reports everything besides driving (heating, 12 V, the DC/DC) as
  # one figure, so the model must not add a base load on top of it.
  m = EnergyModel()
  v = 100 * KMH
  driving = m.roll + m.drag * v * v
  assert abs(m.wh_per_km(v, aux_w=1700) - driving - 1700 / v / 3.6) < 1e-9


def test_unknown_aux_power_falls_back_to_the_base_load():
  from openpilot.tavascan_eco.model import BASE_AUX_W
  m = EnergyModel()
  assert m.wh_per_km(100 * KMH) == m.wh_per_km(100 * KMH, aux_w=BASE_AUX_W)


def test_plan_takes_the_energy_per_percent():
  m = EnergyModel()
  lean = plan(m, soc_pct=50, km_left=200, reserve_pct=10, wh_per_pct=600)
  full = plan(m, soc_pct=50, km_left=200, reserve_pct=10, wh_per_pct=770)
  assert abs(lean.allowed_wh_km - 40 * 600 / 200) < 1e-9
  assert lean.cap < full.cap


def test_the_cold_costs_the_same_extra_at_every_speed():
  # 71 drives, -1..20 C (2026-12-14): about 1.5 Wh/km more per degree colder,
  # with the heating already taken off, at town and motorway speeds alike.
  for v in (60 * KMH, 110 * KMH):
    extra = EnergyModel(temp_c=0.0).wh_per_km(v) - EnergyModel(temp_c=15.0).wh_per_km(v)
    assert abs(extra - 22.5) < 0.01


def test_unknown_temperature_is_the_plain_physics():
  assert EnergyModel(temp_c=None).wh_per_km(30.0) == EnergyModel(temp_c=15.0).wh_per_km(30.0)


def test_the_cold_tightens_the_cap():
  warm = plan(EnergyModel(temp_c=15.0), soc_pct=50, km_left=200, reserve_pct=10)
  cold = plan(EnergyModel(temp_c=0.0), soc_pct=50, km_left=200, reserve_pct=10)
  assert cold.cap < warm.cap
