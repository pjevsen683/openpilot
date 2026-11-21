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
