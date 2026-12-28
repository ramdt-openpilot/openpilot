from openpilot.sunnypilot.selfdrive.controls.lib.green_go import (
  GO_CUE_TIME, LAUNCH_ACCEL, MIN_STOPPED, GoOnGreen, StopBehavior)

DT = 0.05


def step(g, n, v=0.0, dist=0.5, model_stop=True, model_accel=-0.05, lead=False, d_rel=100.0, brake=False, gas=False, resume=False):
  out = None
  for _ in range(n):
    out = g.update(v, dist, model_stop, model_accel, lead, d_rel, brake, model_accel, model_stop, gas, resume)
  return out


def frames(s):
  return int(round(s / DT))


class TestGoOnGreen:
  def test_model_decides_changes_nothing(self):
    g = GoOnGreen(DT, StopBehavior.MODEL_DECIDES, MIN_STOPPED)
    assert step(g, frames(5)) == (-0.05, True)
    assert step(g, frames(2), dist=30) == (-0.05, True)  # no early go
    g = GoOnGreen(DT, StopBehavior.MODEL_DECIDES, MIN_STOPPED)
    assert step(g, 3, dist=30, model_stop=False, model_accel=0.6) == (0.6, False)  # no minimum stop

  def test_minimum_stop_even_if_the_model_says_go(self):
    # stop sign: the model's plan says go right after stopping; the truck still holds until MIN_STOPPED
    g = GoOnGreen(DT, StopBehavior.GO_WHEN_CLEAR, MIN_STOPPED)
    a, stop = step(g, frames(MIN_STOPPED) - 2, dist=30, model_stop=False, model_accel=0.6)
    assert stop is True and a <= 0.0
    a, stop = step(g, frames(GO_CUE_TIME) + 2, dist=30, model_stop=False, model_accel=0.6)
    assert stop is False and a == 0.6

  def test_no_minimum_stop_behind_a_car(self):
    g = GoOnGreen(DT, StopBehavior.GO_WHEN_CLEAR, MIN_STOPPED)
    assert step(g, 5, model_stop=False, model_accel=0.6, lead=True, d_rel=8.0) == (0.6, False)

  def test_red_light_holds(self):
    g = GoOnGreen(DT, StopBehavior.GO_WHEN_CLEAR, MIN_STOPPED)
    assert step(g, frames(60)) == (-0.05, True)

  def test_goes_half_a_second_after_the_cue(self):
    g = GoOnGreen(DT, StopBehavior.GO_WHEN_CLEAR, MIN_STOPPED)
    step(g, frames(5))
    assert step(g, frames(GO_CUE_TIME) - 1, dist=30)[1] is True  # not yet
    a, stop = step(g, 1, dist=30)
    assert stop is False and a == LAUNCH_ACCEL

  def test_no_go_with_a_car_ahead(self):
    g = GoOnGreen(DT, StopBehavior.GO_WHEN_CLEAR, MIN_STOPPED)
    step(g, frames(5), lead=True, d_rel=8.0)
    assert step(g, frames(3), dist=40, lead=True, d_rel=8.0)[1] is True

  def test_green_soon_after_stopping_goes_at_the_minimum(self):
    g = GoOnGreen(DT, StopBehavior.GO_WHEN_CLEAR, MIN_STOPPED)
    step(g, frames(1.0))
    assert step(g, frames(MIN_STOPPED - 1.0) - 2, dist=30)[1] is True  # cue present, still inside the minimum stop
    assert step(g, frames(GO_CUE_TIME) + 2, dist=30)[1] is False

  def test_short_blip_does_not_count(self):
    g = GoOnGreen(DT, StopBehavior.GO_WHEN_CLEAR, MIN_STOPPED)
    step(g, frames(5))
    step(g, frames(0.3), dist=30)
    assert step(g, frames(5))[1] is True

  def test_cancels_on_model_brake_lead_driver_brake_or_shrinking_plan(self):
    for kw in ({"model_accel": -0.5}, {"lead": True, "d_rel": 10.0}, {"brake": True}, {"dist": 5.0}):
      g = GoOnGreen(DT, StopBehavior.GO_WHEN_CLEAR, MIN_STOPPED)
      step(g, frames(5))
      assert step(g, frames(1), dist=30)[1] is False
      cancel = {"dist": 30, **kw}
      assert step(g, 1, **cancel)[1] is True, kw

  def test_hands_back_once_moving_or_model_agrees(self):
    g = GoOnGreen(DT, StopBehavior.GO_WHEN_CLEAR, MIN_STOPPED)
    step(g, frames(5))
    step(g, frames(1), dist=30)
    assert step(g, 1, v=3.5, dist=30, model_accel=0.8) == (0.8, True)  # past RELEASE_SPEED: normal plan
    g = GoOnGreen(DT, StopBehavior.GO_WHEN_CLEAR, MIN_STOPPED)
    step(g, frames(5))
    step(g, frames(1), dist=30)
    assert step(g, 1, dist=30, model_stop=False, model_accel=0.9) == (0.9, False)  # model asks for more: its accel
    # the model's flag blinking off and on again (d68 at 64.0 s) does not stop the launch
    assert step(g, 1, dist=30, model_stop=True, model_accel=0.0) == (LAUNCH_ACCEL, False)


class TestMinimumStopSetting:
  def test_owner_minimum_is_used_and_clamped(self):
    for setting, expected in ((1.0, 1.0), (3.0, 3.0), (0.0, 0.5), (5.0, 3.0)):
      assert GoOnGreen(DT, StopBehavior.GO_WHEN_CLEAR, setting).min_stopped == expected

  def test_three_second_minimum_holds_then_goes_when_clear(self):
    g = GoOnGreen(DT, StopBehavior.GO_WHEN_CLEAR, 3.0)
    assert step(g, frames(3.0) - 2, dist=30, model_stop=False, model_accel=0.6)[1] is True
    assert step(g, frames(GO_CUE_TIME) + 2, dist=30, model_stop=False, model_accel=0.6)[1] is False

  def test_go_when_clear_is_not_a_timer(self):
    # red light (or a stop sign where the model's path stays closed): no go however long the stop
    g = GoOnGreen(DT, StopBehavior.GO_WHEN_CLEAR, 1.0)
    assert step(g, frames(60)) == (-0.05, True)


class TestWaitForDriver:
  def test_holds_even_when_the_model_says_go(self):
    g = GoOnGreen(DT, StopBehavior.WAIT_FOR_DRIVER, MIN_STOPPED)
    a, stop = step(g, frames(30), dist=40, model_stop=False, model_accel=0.8)
    assert stop is True and a <= 0.0

  def test_gas_or_resume_hands_back_to_the_model(self):
    for kw in ({"gas": True}, {"resume": True}):
      g = GoOnGreen(DT, StopBehavior.WAIT_FOR_DRIVER, MIN_STOPPED)
      step(g, frames(5), dist=40, model_stop=False, model_accel=0.8)
      step(g, 1, dist=40, model_stop=False, model_accel=0.8, **kw)
      assert step(g, 1, dist=40, model_stop=False, model_accel=0.8) == (0.8, False), kw
      # the model's own stop still counts after the hand back
      assert step(g, 1) == (-0.05, True)

  def test_next_stop_holds_again(self):
    g = GoOnGreen(DT, StopBehavior.WAIT_FOR_DRIVER, MIN_STOPPED)
    step(g, frames(2), gas=True)
    step(g, frames(5), v=10.0, model_stop=False, model_accel=0.5)  # driving
    assert step(g, frames(2), dist=40, model_stop=False, model_accel=0.8)[1] is True

  def test_no_hold_behind_a_car(self):
    g = GoOnGreen(DT, StopBehavior.WAIT_FOR_DRIVER, MIN_STOPPED)
    assert step(g, frames(3), model_stop=False, model_accel=0.6, lead=True, d_rel=8.0) == (0.6, False)

  def test_no_effect_while_moving(self):
    g = GoOnGreen(DT, StopBehavior.WAIT_FOR_DRIVER, MIN_STOPPED)
    assert step(g, frames(3), v=5.0, model_stop=False, model_accel=0.3) == (0.3, False)



class TestSettingsFile:
  def test_missing_or_bad_file_is_model_decides(self, tmp_path):
    from openpilot.sunnypilot.selfdrive.controls.lib.green_go import read_settings
    assert read_settings(str(tmp_path / "none.json")) == (StopBehavior.MODEL_DECIDES, MIN_STOPPED)
    for bad in ("{", "[]", '{"behavior": 7}', '{"behavior": "x"}'):
      p = tmp_path / "bad.json"
      p.write_text(bad)
      assert read_settings(str(p)) == (StopBehavior.MODEL_DECIDES, MIN_STOPPED), bad

  def test_round_trip_and_clamp(self, tmp_path):
    from openpilot.sunnypilot.selfdrive.controls.lib.green_go import read_settings, write_settings
    p = str(tmp_path / "s.json")
    write_settings(StopBehavior.MODEL_DECIDES, 2.5, p)
    assert read_settings(p) == (StopBehavior.MODEL_DECIDES, 2.5)
    write_settings(StopBehavior.WAIT_FOR_DRIVER, 9.0, p)
    assert read_settings(p) == (StopBehavior.WAIT_FOR_DRIVER, 3.0)

  def test_go_when_clear_is_off_until_reenabled(self, tmp_path, monkeypatch):
    import openpilot.sunnypilot.selfdrive.controls.lib.green_go as gg
    p = str(tmp_path / "s.json")
    gg.write_settings(StopBehavior.GO_WHEN_CLEAR, 2.0, p)
    assert gg.read_settings(p) == (StopBehavior.MODEL_DECIDES, 2.0)
    monkeypatch.setattr(gg, "GO_WHEN_CLEAR_AVAILABLE", True)
    assert gg.read_settings(p) == (StopBehavior.GO_WHEN_CLEAR, 2.0)
