from openpilot.tavascan_eco.calibrate import Calibrator
from openpilot.tavascan_eco.model import EnergyModel

KMH = 1 / 3.6


def drive(cal, true_scale, v, seconds, aux_w=0.0, t0=0.0, temp_c=None):
  """Feeds a steady drive whose real battery power is the model at true_scale."""
  truth = EnergyModel(scale=true_scale, temp_c=temp_c)
  power_w = truth.wh_per_km(v, aux_w) * v * 3.6
  for i in range(seconds):
    cal.update(t0 + i, v, power_w, aux_w, temp_c)
  return cal


def test_starts_from_the_physics():
  assert Calibrator().scale == 1.0


def test_learns_a_thirstier_car():
  cal = drive(Calibrator(), 1.25, 110 * KMH, 3600)
  assert abs(cal.scale - 1.25) < 0.05


def test_heating_is_not_mistaken_for_drag():
  cal = drive(Calibrator(), 1.0, 100 * KMH, 3600, aux_w=2500)
  assert abs(cal.scale - 1.0) < 0.05


def test_cold_is_not_mistaken_for_a_thirstier_car():
  # The model already knows the cold costs more; the scale is what is left.
  cal = drive(Calibrator(), 1.0, 100 * KMH, 3600, temp_c=-5.0)
  assert abs(cal.scale - 1.0) < 0.02


def test_a_few_hundred_metres_do_not_move_it_much():
  cal = drive(Calibrator(), 1.6, 50 * KMH, 30)
  assert cal.scale < 1.1


def test_follows_a_change_in_conditions():
  cal = drive(Calibrator(), 1.0, 110 * KMH, 3600)
  cal = drive(cal, 1.3, 110 * KMH, 3600, t0=3600)
  assert abs(cal.scale - 1.3) < 0.07


def test_measured_efficiency_over_the_window():
  cal = Calibrator()
  assert cal.km_per_kwh is None
  drive(cal, 1.0, 100 * KMH, 900)
  truth = 1000 / EnergyModel().wh_per_km(100 * KMH, 0.0)
  assert abs(cal.km_per_kwh - truth) < 0.1


def test_city_driving_does_not_move_it():
  # Stop-go costs more than the steady-speed physics, but the cap is for the
  # motorway; replaying four drives, learning from town made it worse there.
  cal = drive(Calibrator(), 1.5, 50 * KMH, 3600)
  assert cal.scale == 1.0


def test_twenty_km_move_it_only_partway():
  # Replays showed fast learning made the 10 km forecast worse than the plain
  # physics: hills and traffic over 20 km are not the car. Trust grows over ~80 km.
  cal = drive(Calibrator(), 1.3, 110 * KMH, 650)
  assert 1.0 < cal.scale < 1.15


def test_no_power_reading_learns_nothing():
  cal = Calibrator()
  for i in range(3600):
    cal.update(i, 110 * KMH, None, 0.0)
  assert cal.scale == 1.0 and cal.km_per_kwh is None
