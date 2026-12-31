from openpilot.sunnypilot.selfdrive.controls.lib.camry_ease_off import CamryEaseOff, ease_cap, A_FLOOR, J_ON, J_RELEASE, MAX_V, STOP_DISTANCE

DT = 0.05
T_FOLLOW = 1.45


def step(e, v=6.0, a=1.0, prev=1.0, present=True, radar=True, d=14.7, vl=6.0, al=0.0, gas=False):
  return e.update(v, a, prev, present, radar, d, vl, al, T_FOLLOW, gas)


class TestCamryEaseOff:
  def test_eases_when_the_lead_starts_slowing(self):
    e = CamryEaseOff(DT)
    out = [1.0]
    for _ in range(40):
      out.append(step(e, prev=out[-1], al=-1.2))
    assert out[-1] < 0.0
    assert all(b - a >= -J_ON * DT - 1e-6 for a, b in zip(out, out[1:], strict=False))  # no step

  def test_never_brakes_harder_than_the_floor(self):
    e = CamryEaseOff(DT)
    out = 1.0
    for _ in range(100):
      out = step(e, v=10.0, prev=out, d=8.0, vl=1.0, al=-3.0)
    assert abs(out + A_FLOOR) < 1e-6

  def test_never_raises_a_request(self):
    e = CamryEaseOff(DT)
    for a in (-3.0, -1.0, -0.2, 0.0, 0.4, 1.5):
      for vl, al in ((2.0, -2.0), (6.0, 0.0), (12.0, 1.5)):
        for _ in range(10):
          assert step(e, a=a, prev=a, vl=vl, al=al) <= a

  def test_lead_pulling_away_is_untouched(self):
    e = CamryEaseOff(DT)
    for _ in range(40):
      assert step(e, v=4.0, a=1.3, prev=1.3, d=13.0, vl=7.0, al=1.0) == 1.3
    assert not e.active

  def test_room_to_spare_is_untouched(self):
    e = CamryEaseOff(DT)
    for _ in range(40):
      assert step(e, a=0.5, prev=0.5, d=23.0, vl=5.5) == 0.5  # 8 m more than it needs

  def test_only_radar_lead_low_speed_and_no_gas(self):
    for kw in ({"radar": False}, {"present": False}, {"v": MAX_V + 1}, {"v": 1.0}, {"d": STOP_DISTANCE + 3.0 * 6.0 + 1}, {"gas": True}):
      e = CamryEaseOff(DT)
      for _ in range(20):
        assert step(e, **{"vl": 1.0, "al": -3.0, **kw}) == 1.0, kw

  def test_hands_back_smoothly_and_gas_at_once(self):
    e = CamryEaseOff(DT)
    out = 1.0
    for _ in range(60):
      out = step(e, prev=out, al=-1.2)
    first = step(e, prev=out, present=False)
    assert first <= out + J_RELEASE * DT + 1e-6
    for _ in range(60):
      out = step(e, prev=out, present=False)
    assert out == 1.0 and not e.active
    for _ in range(60):
      out = step(e, prev=out, al=-1.2)
    assert step(e, prev=out, al=-1.2, gas=True) == 1.0

  def test_longer_follow_time_eases_sooner(self):
    assert ease_cap(6.0, 0.5, 15.0, 6.0, 0.0, 1.75) < ease_cap(6.0, 0.5, 15.0, 6.0, 0.0, 1.45)
