from openpilot.sunnypilot.selfdrive.controls.lib.radar_lead_match import confirms_camera_lead

KMH = 1 / 3.6


def test_radar_lead_the_camera_misjudges_is_used():
  # 2026-11-20 07:32: the camera put the lead at 45 m, the radar at 62 m, the
  # same car straight ahead at the same speed
  assert confirms_camera_lead(62.4, 0.0, 85 * KMH, 45.0, 0.2, 80 * KMH)
  # in low sun the camera puts it too far instead: 81 m against 58 m
  assert confirms_camera_lead(58.1, 0.1, 75 * KMH, 81.0, 0.3, 73 * KMH)


def test_a_car_in_the_next_lane_is_not_the_lead():
  assert not confirms_camera_lead(55.0, 3.4, 85 * KMH, 45.0, 0.2, 82 * KMH)


def test_a_standing_object_is_not_a_moving_lead():
  assert not confirms_camera_lead(55.0, 0.2, 0.0, 45.0, 0.2, 80 * KMH)


def test_a_car_much_further_ahead_is_not_the_lead():
  # the camera sees a car at 30 m; a radar target at 70 m is another car
  assert not confirms_camera_lead(70.0, 0.0, 80 * KMH, 30.0, 0.0, 80 * KMH)
  assert not confirms_camera_lead(15.0, 0.0, 80 * KMH, 40.0, 0.0, 80 * KMH)
