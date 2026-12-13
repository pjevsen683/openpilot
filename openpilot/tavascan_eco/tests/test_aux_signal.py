from openpilot.tavascan_soc import signals


def hvem_02(aux_raw: int, climate_raw: int = 60) -> bytes:
  x = (aux_raw << 15) | (climate_raw << 24) | (500 << 32)
  return x.to_bytes(8, "little")


def test_aux_power_is_read_from_hvem_02():
  # HVEM_IstLeistungNA, 15|9 at 50 W: 34 -> 1700 W. Climate_Vorgabe (60 -> 3000 W)
  # is a budget for the climate, not what it draws.
  got = signals.decode({signals.ADDR_HVEM_02: [hvem_02(34)]})
  assert got["aux_w"] == 1700
  assert got["climate_w"] == 3000


def test_aux_power_init_and_error_values_are_ignored():
  got = signals.decode({signals.ADDR_HVEM_02: [hvem_02(510), hvem_02(511)]})
  assert "aux_w" not in got
