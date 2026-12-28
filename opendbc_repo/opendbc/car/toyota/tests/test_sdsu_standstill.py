"""2018 Camry with SmartDSU + stop-and-go hack (route 00000d81).

1. Engaged at a stop with the brake held, the PCM starts in cruise standstill (CRUISE_STATE 7). With RELEASE_STANDSTILL
   always set it let go of the brakes about 3 s later and the car rolled toward a stopped car while -2.5 was requested.
   The controller now holds the PCM's standstill until the planner asks to move.
2. The SmartDSU heartbeat (0x2FF, ~33 Hz) paused for 0.36 and 0.42 s; at its learned rate that was a CAN error and an
   immediate disable. It is now expected at 10 Hz: missing only after 1 s.
"""
from opendbc.car import Bus, DT_CTRL, structs
from opendbc.car.toyota.carstate import CarState, SDSU_MIN_FREQ
from opendbc.car.toyota.tests.test_sdsu_braking import make_ci
from opendbc.car.toyota.values import CAR
from opendbc.sunnypilot.car.toyota.values import ToyotaFlagsSP

LongCtrlState = structs.CarControl.Actuators.LongControlState
SDSU_FRAME = bytes.fromhex("00020000")  # logged on route 00000d81


def release_sent(can_sends):
  for addr, dat, _ in can_sends:
    if addr == 0x343:
      return (dat[3] >> 7) & 1  # RELEASE_STANDSTILL, bit 31
  return None


def camry(hack=True):
  ci = make_ci(CAR.TOYOTA_CAMRY)
  if hack:
    ci.CP_SP.flags |= ToyotaFlagsSP.STOP_AND_GO_HACK.value
  return ci


def step(ci, accel, pcm_status, now, stopping=True, resume=False, v=0.0):
  cc = structs.CarControl()
  cc.enabled = cc.longActive = True
  cc.cruiseControl.resume = resume
  cc.orientationNED = [0., 0., 0.]
  cc.actuators.accel = accel
  cc.actuators.longControlState = LongCtrlState.stopping if stopping else LongCtrlState.pid
  ci.CS.out.vEgo, ci.CS.out.aEgo = v, 0.0
  ci.CS.out.standstill = v < 0.01
  ci.CS.out.cruiseState.enabled = True
  ci.CS.out.cruiseState.standstill = pcm_status == 7
  ci.CS.pcm_acc_status = pcm_status
  _, sends = ci.apply(cc.as_reader(), structs.CarControlSP(), now)
  return release_sent(sends)


def run(ci, accel, pcm_status, seconds, stopping=True, resume=False, v=0.0):
  out = []
  for k in range(int(seconds / DT_CTRL)):
    r = step(ci, accel, pcm_status, int(k * DT_CTRL * 1e9), stopping, resume, v)
    if r is not None:
      out.append(r)
  return out


class TestSdsuStandstill:
  def test_flags(self):
    ci = camry()
    assert ci.CC.CP_SP.flags & ToyotaFlagsSP.STOP_AND_GO_HACK and ci.CC.sdsu_tssp

  def test_engaged_at_stop_holds_until_planner_moves(self):
    ci = camry()
    held = run(ci, -2.0, 7, 5.0)
    assert held and all(r == 0 for r in held)  # PCM keeps its standstill: no roll toward the car ahead
    # longcontrol keeps asking to stop while cruise standstill is set; the planner's resume releases the hold
    early = run(ci, -2.0, 7, 0.4, resume=True)
    assert early and all(r == 0 for r in early)  # a short resume blip does not release it
    go = run(ci, -2.0, 7, 0.5, resume=True)
    assert go and go[-1] == 1  # resume held 0.5 s at a standstill: released

  def test_resume_blip_while_settling_keeps_hold(self):
    # route 00000d82 3:35: resume true for 0.95 s while the car was still rolling at 0.3 m/s after engaging
    ci = camry()
    sent = run(ci, -2.0, 7, 0.95, resume=True, v=0.3) + run(ci, -2.0, 7, 2.0)
    assert sent and all(r == 0 for r in sent)

  def test_positive_accel_releases(self):
    ci = camry()
    run(ci, -2.0, 7, 1.0)
    go = run(ci, 0.5, 7, 0.1, stopping=False)
    assert go and all(r == 1 for r in go)

  def test_normal_hack_stop_unchanged(self):
    # openpilot brought the car to a stop itself: the PCM never entered standstill, the hack keeps releasing
    ci = camry()
    sent = run(ci, -2.0, 8, 3.0)
    assert sent and all(r == 1 for r in sent)

  def test_without_hack_unchanged(self):
    # stock behaviour: request standstill on entering it, cleared once the PCM is in standstill
    ci = camry(hack=False)
    ci.CC.last_standstill = False
    assert step(ci, -2.0, 8, 0) == 0
    sent = run(ci, -2.0, 7, 1.0)
    assert sent and all(r == 1 for r in sent)


class TestSdsuHeartbeat:
  def _parser(self, smart_dsu=True):
    ci = make_ci(CAR.TOYOTA_CAMRY, smart_dsu=smart_dsu)
    return CarState.get_can_parsers(ci.CP, ci.CP_SP)[Bus.pt]

  def test_expected_rate(self):
    cp = self._parser()
    st = cp.message_states[0x2FF]
    assert st.frequency == SDSU_MIN_FREQ and st.timeout_threshold == 1e9
    assert 0x2FF not in self._parser(smart_dsu=False).message_states

  def test_pause_tolerated_dead_caught(self):
    cp = self._parser()
    st = cp.message_states[0x2FF]
    t = 0
    for _ in range(100):  # 3 s of heartbeat at 30 ms
      t += 30_000_000
      cp.update([(t, [(0x2FF, SDSU_FRAME, 0)])])
    assert st.frequency == SDSU_MIN_FREQ  # not re-learned at 33 Hz
    assert st.valid(t + 420_000_000, False)  # the 0.42 s pause from route 00000d81
    assert not st.valid(t + 1_100_000_000, False)  # a SmartDSU that stopped sending
