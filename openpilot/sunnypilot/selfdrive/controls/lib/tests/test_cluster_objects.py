from openpilot.sunnypilot.selfdrive.controls.lib.cluster_objects import EMPTY, pick


def pt(i, d, y, v_rel=0.0, v_abs=25.0):
  return {"id": i, "d": d, "y": y, "v_rel": v_rel, "v_abs": v_abs}


def slot(out, n):
  return out[4 * n:4 * n + 4]


def test_nothing_seen_sends_empty_slots():
  assert pick([], 25.0) == EMPTY
  assert len(EMPTY) == 24


def test_lanes_and_order_match_the_cluster_message():
  # y is positive right here; the cluster wants positive left.
  out = pick([pt(1, 40, 0.2), pt(2, 30, -3.6), pt(3, 20, 3.7), pt(4, 80, 0.0), pt(5, 60, -3.5), pt(6, 90, 3.4)], 25.0)
  # Same_01, Left_01, Right_01, Same_02, Left_02, Right_02
  assert [slot(out, n)[1] for n in range(6)] == [40, 30, 20, 80, 60, 90]
  assert slot(out, 1)[2] == 3.6 and slot(out, 2)[2] == -3.7


def test_two_nearest_per_lane():
  out = pick([pt(1, 90, 0.1), pt(2, 30, 0.0), pt(3, 60, -0.3)], 25.0)
  assert slot(out, 0)[1] == 30 and slot(out, 3)[1] == 60


def test_object_ids_fit_six_bits_and_are_never_zero():
  out = pick([pt(63, 40, 0.0), pt(126, 30, -3.6), pt(0, 20, 3.7)], 25.0)
  ids = [slot(out, n)[0] for n in range(3)]
  assert all(1 <= i <= 63 for i in ids)


def test_outside_the_lanes_is_left_out():
  assert pick([pt(1, 40, 7.0), pt(2, 40, -6.0), pt(3, 200, 0.0)], 25.0) == EMPTY


def test_standing_clutter_is_dropped_at_speed_but_kept_in_a_queue():
  sign = pt(1, 50, 3.0, v_rel=-25.0, v_abs=0.0)
  assert pick([sign], 25.0) == EMPTY
  assert pick([pt(1, 8, 0.0, v_rel=0.0, v_abs=0.0)], 0.0)[1] == 8
