import csv
import os
from types import SimpleNamespace

from openpilot.sunnypilot.selfdrive.car import toyota_low_speed as tls
from openpilot.sunnypilot.selfdrive.car.toyota_low_speed import PCM_ACTIVE, PCM_DOWN, PCM_UP, LowSpeedCap

FIXTURE = os.path.join(os.path.dirname(__file__), "data", "camry_stalk_d6e.csv")
HOLD_FIXTURE = os.path.join(os.path.dirname(__file__), "data", "camry_stalk_hold_d70.csv")


def _replay(path):
  c = LowSpeedCap()
  caps = []
  with open(path) as f:
    for r in csv.DictReader(f):
      caps.append((float(r["t"]), c.update(r["enabled"] == "1", float(r["dash_mph"]), int(r["pcm_status"]), float(r["v_ego_mph"]))))
  return lambda t: min(caps, key=lambda tc: abs(tc[0] - t))[1]


def _press(cap, status, dash, v=0.0, engaged=True, frames=3, rest=30):
  out = None
  for _ in range(frames):
    out = cap.update(engaged, dash, status, v)
  for _ in range(rest):
    out = cap.update(engaged, dash, PCM_ACTIVE, v)
  return out


class TestLowSpeedCap:
  def test_down_at_floor_steps_lower_to_min(self):
    c = LowSpeedCap()
    assert _press(c, PCM_ACTIVE, 28) is None
    assert _press(c, PCM_DOWN, 28) == 27
    assert _press(c, PCM_DOWN, 28) == 26
    for _ in range(40):
      last = _press(c, PCM_DOWN, 28)
    assert last == tls.MIN_MPH

  def test_step_down_onto_28_is_not_a_virtual_step(self):
    c = LowSpeedCap()
    _press(c, PCM_ACTIVE, 29)
    for _ in range(3):           # the dash changes ~10 ms before the pulse
      c.update(True, 28, PCM_ACTIVE, 0)
    assert _press(c, PCM_DOWN, 28) is None

  def test_up_returns_to_car_and_above_28_is_normal(self):
    c = LowSpeedCap()
    _press(c, PCM_ACTIVE, 28)
    assert _press(c, PCM_DOWN, 28) == 27
    assert _press(c, PCM_UP, 29) is None
    assert _press(c, PCM_DOWN, 35) is None

  def test_set_while_slow_holds_current_speed(self):
    c = LowSpeedCap()
    _press(c, PCM_ACTIVE, 28, v=15.2, engaged=False)
    assert _press(c, PCM_ACTIVE, 28, v=15.2) == 15
    assert _press(c, PCM_DOWN, 28, v=15.0) == 14
    c2 = LowSpeedCap()
    _press(c2, PCM_ACTIVE, 28, v=2.0, engaged=False)
    assert _press(c2, PCM_ACTIVE, 28, v=2.0) is None   # at a stop: follow the car ahead normally

  def test_hold_at_floor_steps_by_5(self):
    c = LowSpeedCap()
    _press(c, PCM_ACTIVE, 28)
    seen = []
    for _ in range(int(0.70 * 100) + 4 * 72 + 5):
      seen.append(c.update(True, 28, PCM_DOWN, 0))
    assert seen[0] == 27                  # the press itself: -1, like a tap
    assert seen[69] == 25                 # 0.70 s: next multiple of 5
    assert seen[69 + 72] == 20 and seen[69 + 144] == 15 and seen[69 + 216] == 10 and seen[69 + 288] == 5
    assert _press(c, PCM_ACTIVE, 28) == 5

  def test_short_tap_never_hold_steps(self):
    c = LowSpeedCap()
    _press(c, PCM_ACTIVE, 28)
    assert _press(c, PCM_DOWN, 28, frames=6) == 27

  def test_disengage_clears(self):
    c = LowSpeedCap()
    _press(c, PCM_ACTIVE, 28)
    _press(c, PCM_DOWN, 28)
    assert _press(c, PCM_ACTIVE, 28, engaged=False) is None
    assert _press(c, PCM_ACTIVE, 28) is None

  def test_replay_owner_stalk_test(self):
    """Owner's parked stalk test (drive 00000d6e): ups to 33, downs to 28, three downs at 28, an up, re-set, downs at 28."""
    c = LowSpeedCap()
    caps = []
    with open(FIXTURE) as f:
      for r in csv.DictReader(f):
        caps.append((float(r["t"]), c.update(r["enabled"] == "1", float(r["dash_mph"]), int(r["pcm_status"]), float(r["v_ego_mph"]))))
    at = lambda t: min(caps, key=lambda tc: abs(tc[0] - t))[1]  # noqa: E731
    assert at(66.0) is None      # dash 29-33, normal
    assert at(70.9) is None      # stepped 29 -> 28: still the car's 28
    assert at(71.5) == 27 and at(72.1) == 26 and at(72.9) == 25
    assert at(73.5) is None      # up press: back to the car (29)
    assert at(80.0) is None      # disengaged
    assert at(82.4) == 27 and at(83.0) == 26


  def test_replay_owner_holds(self):
    """Owner's drive 00000d70: taps 28 -> 15, two holds at 28, an up hold to 50, a down hold 45 -> 28 and on, then taps."""
    at = _replay(HOLD_FIXTURE)
    assert at(61.5) == 15
    assert at(65.2) == 14 and at(65.6) == 10 and at(66.3) == 5   # hold at 28: -1, then 10, 5 at the car's 0.72 s rhythm
    assert at(70.0) == 5 and at(74.0) == 5                         # floor of 5
    assert at(78.0) is None                                        # up hold: the car's speed (30 -> 50)
    assert at(85.5) is None                                        # down hold: the car stepping 45 -> 28
    assert at(86.1) == 25                                          # still held at 28: carries on below
    assert at(90.2) == 21                                          # then four taps


class TestSettings:
  def test_file(self, tmp_path):
    f = str(tmp_path / "low.json")
    assert not tls.read_enabled(f)
    tls.write_enabled(True, f)
    assert tls.read_enabled(f)
    open(f, "w").write('{"mph": 20}')     # first version's file
    assert tls.read_enabled(f)
    open(f, "w").write("{broken")
    assert not tls.read_enabled(f)

  def test_availability(self):
    assert tls.cap_available(SimpleNamespace(brand="toyota", openpilotLongitudinalControl=True, pcmCruise=True))
    assert not tls.cap_available(SimpleNamespace(brand="toyota", openpilotLongitudinalControl=False, pcmCruise=True))
    assert not tls.cap_available(SimpleNamespace(brand="chrysler", openpilotLongitudinalControl=True, pcmCruise=True))
