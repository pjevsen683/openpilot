from openpilot.sunnypilot.selfdrive.controls.lib.radar_lead_match import confirms_camera_lead, pick_lead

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


def test_the_car_beyond_one_still_leaving_our_lane_is_not_taken():
  # 2026-11-20 15:26:21.7: the lead at 39 m was moving out (y +1.3, +2.4 half a second on), the camera
  # already looked past it at 47 m; the car beyond, at 80 m, matched the camera
  tracks = [(39.0, 2.4, 102 * KMH), (80.0, -1.3, 106 * KMH), (107.0, 5.8, 122 * KMH)]
  assert pick_lead(tracks, 46.9, -1.1, 96 * KMH) is None
  # once it is out of the lane, the car beyond is the lead
  tracks = [(41.0, 3.4, 103 * KMH), (84.0, 0.3, 106 * KMH)]
  assert pick_lead(tracks, 84.7, -0.4, 106 * KMH) == 1


def test_of_several_matching_targets_the_nearest():
  tracks = [(66.0, 0.3, 85 * KMH), (62.0, 0.0, 85 * KMH), (20.0, 3.5, 85 * KMH)]
  assert pick_lead(tracks, 45.0, 0.2, 80 * KMH) == 1
