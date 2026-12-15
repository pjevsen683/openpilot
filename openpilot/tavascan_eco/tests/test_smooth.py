from openpilot.tavascan_eco.smooth import CapFilter, follow

K = 1 / 3.6


def test_first_cap_is_taken_as_is():
  f = CapFilter()
  assert f.update(100 * K, 0.0) == 100 * K


def test_none_passes_through_and_resets():
  f = CapFilter()
  f.update(100 * K, 0.0)
  assert f.update(None, 1.0) is None
  assert f.update(90 * K, 2.0) == 90 * K


def test_small_changes_are_held():
  f = CapFilter()
  f.update(100 * K, 0.0)
  for t in range(1, 60):
    out = f.update((100 + (1.5 if t % 2 else -1.5)) * K, float(t))
    assert out == 100 * K


def test_a_big_change_is_followed_1_kmh_per_5_s():
  f = CapFilter()
  f.update(100 * K, 0.0)
  outs = [f.update(110 * K, float(t)) for t in range(1, 61)]
  assert abs(outs[4] - 101 * K) < 1e-6     # 5 s in
  assert abs(outs[3] - 100 * K) < 1e-6
  assert abs(outs[-1] - 110 * K) < 2 * K + 1e-6
  steps = [b - a for a, b in zip([100 * K] + outs, outs)]
  assert max(abs(s) for s in steps) <= 1 * K + 1e-6


def test_follow_moves_a_fraction_dt_over_tau():
  assert follow(None, 5.0, 1.0, 300.0) == 5.0
  assert abs(follow(0.0, 300.0, 1.0, 300.0) - 1.0) < 1e-9
  assert follow(0.0, 10.0, 1000.0, 300.0) == 10.0
