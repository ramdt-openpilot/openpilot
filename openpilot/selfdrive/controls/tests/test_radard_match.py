from types import SimpleNamespace

from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA, match_vision_to_track

HUGE = 59874.1  # e^11, what Chronos 1.1 reports for the lead's distance and speed uncertainty


def lead(d, y, v, x_std=1., y_std=.7, v_std=.5):
  return SimpleNamespace(x=[d + RADAR_TO_CAMERA], y=[-y], v=[v], xStd=[x_std], yStd=[y_std], vStd=[v_std])


def track(d, y, v, v_ego):
  return SimpleNamespace(dRel=d, yRel=y, vRel=v - v_ego)


V_EGO = 18.


class TestMatch:
  # 2026-12-27: lead braking at 37.5 m, the next car at 58.6 m closer to the camera's lateral position
  def tracks(self):
    return {35: track(37.5, .08, 9.6, V_EGO), 37: track(58.6, .30, 4.0, V_EGO)}

  def test_next_car_does_not_hide_the_lead(self):
    t = self.tracks()
    for std in (1., HUGE):
      assert match_vision_to_track(V_EGO, lead(37.5, .34, 10.3, std, .76, std), t) is t[35]

  def test_two_sane_tracks_with_huge_std(self):
    # both within 25% of the camera's distance: distance must still count
    t = {1: track(60., .0, 20., V_EGO), 2: track(72., .3, 20., V_EGO)}
    assert match_vision_to_track(V_EGO, lead(60., .34, 20., HUGE, 1., HUGE), t) is t[1]

  def test_nothing_sane(self):
    t = {1: track(90., .0, 20., V_EGO)}
    assert match_vision_to_track(V_EGO, lead(40., .0, 20.), t) is None
    # stationary point well off the camera's speed
    t = {1: track(40., .0, 0., V_EGO)}
    assert match_vision_to_track(V_EGO, lead(40., .0, 20.), t) is None


def test_side_lane_cars_never_reach_lead_matching():
  from opendbc.sunnypilot.car.toyota.values import CUT_IN_TRACK_ID_BASE
  from openpilot.cereal import log
  from openpilot.selfdrive.controls.radard import RadarD

  class SM(dict):
    seen = {'modelV2': True}
    recv_frame = {'carState': 1}
    logMonoTime = {'modelV2': 0}

    def all_checks(self):
      return True

  model = log.Event.new_message().init('modelV2')
  sm = SM(carState=SimpleNamespace(vEgo=2.0), modelV2=model)  # low speed: radard takes any near point in our path as a lead
  points = [SimpleNamespace(trackId=CUT_IN_TRACK_ID_BASE + 3, dRel=8.0, yRel=0.2, vRel=0.0)]
  for _ in range(2):
    model.init('leadsV3', 2)
  rd = RadarD(SimpleNamespace(brand="toyota", flags=0), SimpleNamespace(flags=0))
  errors = log.RadarState.new_message().radarErrors
  rd.update(sm, SimpleNamespace(points=points, errors=errors))
  assert not rd.tracks and not rd.radar_state.leadOne.present
  points[0].trackId = 3
  rd.update(sm, SimpleNamespace(points=points, errors=errors))
  assert rd.radar_state.leadOne.present
