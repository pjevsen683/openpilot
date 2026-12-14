"""Signal definitions for the CAN messages we read on a Cupra Tavascan (MEB GEN2).

All bit positions are little endian, as in the DBC.

Several of the signals occasionally send their maximum value to mean "invalid" --
we saw Nutzbare_Energie send 2046 and Kapazitaet send 409.4 Ah (= 2047 * 0.2).
Each numeric signal therefore has a validity range, and the median is taken over
the sampling window. Without that you get jumps of several percent for no reason.
"""

ADDR_HVEM_02 = 0x5AC       # energy and climate power
ADDR_DIAGNOSE_01 = 0x6B2   # odometer
ADDR_ZV_02 = 0x583         # central locking and doors
ADDR_PLUG = 0x272          # charge plug; not in the DBC
ADDR_SOC = 0x14A           # state of charge; not in the DBC
ADDR_BATT = 0xCF           # battery current and voltage; not in the DBC
ADDR_TEMP = 0x5E1          # Klima_Sensor_02, outside temperature


def _bits(data: bytes, start: int, length: int) -> int:
  return (int.from_bytes(data, "little") >> start) & ((1 << length) - 1)


# name -> (address, start bit, bit count, scale, min_valid_raw, max_valid_raw)
# Climate power has min 0: zero watts means "climate off" and is a valid reading.
# Energy and odometer have min 1, since zero there is implausible and in practice
# means the signal has not been populated yet.
NUMERIC = {
  "energy_raw":   (ADDR_HVEM_02, 32, 11, 1.0, 1, 2040),
  # Climate power budget (Leistung_Klima_Vorgabe): what the climate may draw,
  # about 3 kW at 0 C on 2026-12-13 while the car's total aux was ~1.7 kW.
  "climate_w":    (ADDR_HVEM_02, 24, 8, 50.0, 0, 254),
  # Everything besides driving: heating, 12 V, DC/DC (HVEM_IstLeistungNA).
  # 510 is init, 511 error.
  "aux_w":        (ADDR_HVEM_02, 15, 9, 50.0, 0, 509),
  "odometer_km":  (ADDR_DIAGNOSE_01, 8, 20, 1.0, 1, 1048570),
  # Charge plug: 5 with the plug in, 0 without. Found by recording the bus
  # while parked and checked both ways against the go-e wallbox on 2026-10-06:
  # 5 -> 0 at 06:16:48.9 (wallbox 06:16:51), 0 -> 5 at 17:30:06 (wallbox
  # 17:30:11), and 0 in every wake-up and every drive in between. Only 0 and 5
  # have been seen; anything else is passed through raw rather than guessed at.
  "plug_state":   (ADDR_PLUG, 28, 4, 1.0, 0, 15),
  # State of charge in half percent, byte 19 of a 32-byte message on bus 1.
  # Found on 2026-10-10 as the only field outside HVEM_02 that follows the
  # energy counter across every drive (r = 0.999); the other bytes are a
  # checksum, a counter and constants. Its offset from the energy-based
  # estimate changes from drive to drive (+0.5 to +3.3 pp) but holds within a
  # drive, which is what a true SoC does next to an energy figure that moves
  # with battery temperature. Zero is treated as unpopulated, like the energy.
  "soc_pct":      (ADDR_SOC, 152, 8, 0.5, 1, 200),
}

# Bit signals: name -> (address, bit)
BOOLEAN = {
  # ZV_verriegelt_extern_ist. Verified in BOTH directions on 2025-08-20: unlocking
  # from the app gave 1->0, the car's auto-relock 45 s later gave 0->1. Two
  # transitions across 1602 messages, no spurious flips.
  "locked":       (ADDR_ZV_02, 17),
  "door_driver":  (ADDR_ZV_02, 24),
  "door_pass":    (ADDR_ZV_02, 25),
  "door_rear_l":  (ADDR_ZV_02, 26),
  "door_rear_r":  (ADDR_ZV_02, 27),
  "tailgate":     (ADDR_ZV_02, 28),
}

WANTED_ADDRS = {ADDR_HVEM_02, ADDR_DIAGNOSE_01, ADDR_ZV_02, ADDR_PLUG, ADDR_SOC, ADDR_BATT, ADDR_TEMP}

# Battery current and voltage, 0xCF on bus 1, about 10 Hz. Found on 2026-12-14
# as the field that follows the energy counter best (r = 0.98 over 10 min).
# Current: 24|16 at 0.1 A from 16297, positive when discharging; the zero sits
# where the power parked equals the car's aux figure. Voltage: 52|12 at 0.25 V
# (~350 V at half charge). Integrated over 18 drives it gave 741 +- 24 Wh per
# SoC %, steadier than the energy counter (690 +- 60).
BATT_I_ZERO = 16297
BATT_I_SCALE = 0.1
BATT_U_SCALE = 0.25


def battery_power_w(data: bytes) -> float | None:
  u = _bits(data, 52, 12) * BATT_U_SCALE
  if u <= 0:
    return None
  return (BATT_I_ZERO - _bits(data, 24, 16)) * BATT_I_SCALE * u


def decode(frames: dict[int, list[bytes]]) -> dict:
  """frames: address -> list of payloads seen during the sampling window.

  Numeric values are returned as the median over valid readings.
  Bit values are returned as the most common value.
  Signals with no valid data are omitted entirely, so the caller can keep a
  previous value rather than publish something wrong.
  """
  out: dict = {}

  for name, (addr, start, length, scale, min_valid, max_valid) in NUMERIC.items():
    vals = [_bits(d, start, length) for d in frames.get(addr, [])]
    vals = [v for v in vals if min_valid <= v <= max_valid]
    if vals:
      vals.sort()
      out[name] = vals[len(vals) // 2] * scale

  powers = sorted(p for p in (battery_power_w(d) for d in frames.get(ADDR_BATT, [])) if p is not None)
  if powers:
    out["power_w"] = powers[len(powers) // 2]

  # Outside temperature: byte 0 in half degrees from -50; 255 unpopulated.
  temps = sorted(d[0] for d in frames.get(ADDR_TEMP, []) if d and d[0] < 255)
  if temps:
    out["outside_c"] = temps[len(temps) // 2] * 0.5 - 50.0

  for name, (addr, bit) in BOOLEAN.items():
    vals = [(int.from_bytes(d, "little") >> bit) & 1 for d in frames.get(addr, [])]
    if vals:
      out[name] = bool(round(sum(vals) / len(vals)))

  return out
