from openpilot.tavascan_soc import signals


def batt(i_raw: int, u_raw: int) -> bytes:
  return ((i_raw << 24) | (u_raw << 52)).to_bytes(8, "little")


def test_battery_power_is_current_times_voltage():
  # 0xCF: current 24|16 at 0.1 A from 16297 (positive = discharge), voltage 52|12 at 0.25 V.
  got = signals.decode({signals.ADDR_BATT: [batt(16297 - 100, 1400)]})
  assert got["power_w"] == 10.0 * 350.0


def test_regeneration_is_negative_power():
  got = signals.decode({signals.ADDR_BATT: [batt(16297 + 200, 1400)]})
  assert got["power_w"] == -20.0 * 350.0


def test_battery_power_needs_a_voltage():
  got = signals.decode({signals.ADDR_BATT: [batt(16000, 0)]})
  assert "power_w" not in got


def test_outside_temperature_in_half_degrees_from_minus_50():
  got = signals.decode({signals.ADDR_TEMP: [bytes([96, 0, 0, 0, 0, 0, 0, 0])]})
  assert got["outside_c"] == -2.0
