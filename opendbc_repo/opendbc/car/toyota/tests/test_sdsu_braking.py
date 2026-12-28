"""TSS-P + SmartDSU braking: the real Toyota CarController driving a plant fitted from the owner's 2018 Camry logs.

Plant (offline fit, routes d6d/d71, ~950 s of openpilot long): first-order lag tau 0.8 s, braking reaches
0.79/0.74/0.68 of the request at 7-16/16-25/25-34 mph, gas ~1.0.
"""
from opendbc.car import DT_CTRL, structs
from opendbc.car.toyota.carcontroller import SDSU_TSSP_BRAKE_FF_GAIN, is_sdsu_tssp, uses_closed_loop_accel
from opendbc.car.toyota.interface import CarInterface
from opendbc.car.toyota.values import CAR
from opendbc.sunnypilot.car.toyota.values import ToyotaFlagsSP

LongCtrlState = structs.CarControl.Actuators.LongControlState
TAU = 0.8


def plant_gain(v, cmd):
  if cmd >= 0:
    return 1.0
  return float(__import__("numpy").interp(v, [3., 9., 13.], [0.79, 0.74, 0.68]))


def make_ci(car, smart_dsu=True):
  fingerprint = {0: {0x2FF: 8} if smart_dsu else {}}
  fingerprints = {b: dict(fingerprint.get(b, {})) for b in range(7)}
  cp = CarInterface.get_params(car, fingerprints, [], alpha_long=True, is_release=False, docs=False)
  cp_sp = CarInterface.get_params_sp(cp, car, fingerprints, [], alpha_long=True, is_release_sp=False, docs=False)
  return CarInterface(cp, cp_sp)


def accel_sent(can_sends):
  for msg in can_sends:
    if msg[0] == 0x343:
      d = msg[1]
      raw = (d[0] << 8) | d[1]
      return (raw - 65536 if raw & 0x8000 else raw) * 0.001
  return None


def drive(ci, request, v0, seconds, raw=False):
  """request(t) -> accel; returns (t, request, achieved, sent) at 100 Hz."""
  if raw:
    ci.CC.closed_loop_accel = False
    ci.CC.brake_ff_gain = 1.0
  v, a, sent, out, now = v0, 0.0, 0.0, [], 0
  for k in range(int(seconds / DT_CTRL)):
    t = k * DT_CTRL
    cc = structs.CarControl()
    cc.enabled = cc.longActive = True
    cc.orientationNED = [0., 0., 0.]
    cc.actuators.accel = request(t)
    cc.actuators.longControlState = LongCtrlState.pid
    ci.CS.out.vEgo, ci.CS.out.aEgo = v, a
    ci.CS.out.cruiseState.enabled = True
    ci.CS.gvc = a
    ci.CS.pcm_acc_status = 8
    _, sends = ci.apply(cc.as_reader(), structs.CarControlSP(), now)
    s = accel_sent(sends)
    sent = s if s is not None else sent
    a += DT_CTRL / TAU * (plant_gain(v, sent) * sent - a)
    v = max(0.0, v + a * DT_CTRL)
    out.append((t, request(t), a, sent))
    now += int(DT_CTRL * 1e9)
  return out


def _crossings(xs):
  return sum(1 for a, b in zip(xs, xs[1:], strict=False) if (a < 0) != (b < 0))


def ramp_hold(target, ramp_s=2.0):
  return lambda t: target * min(t / ramp_s, 1.0)


class TestSdsuBraking:
  def test_gating(self):
    camry = make_ci(CAR.TOYOTA_CAMRY)
    assert camry.CP.openpilotLongitudinalControl and camry.CP_SP.flags & ToyotaFlagsSP.SMART_DSU
    assert is_sdsu_tssp(camry.CP, camry.CP_SP) and uses_closed_loop_accel(camry.CP, camry.CP_SP)
    assert camry.CC.closed_loop_accel and camry.CC.brake_ff_gain == SDSU_TSSP_BRAKE_FF_GAIN

    no_sdsu = make_ci(CAR.TOYOTA_CAMRY, smart_dsu=False)
    assert not is_sdsu_tssp(no_sdsu.CP, no_sdsu.CP_SP) and not no_sdsu.CC.closed_loop_accel

    # TSS2 behaviour unchanged: closed loop, no boost
    tss2 = make_ci(CAR.TOYOTA_RAV4_TSS2, smart_dsu=False)
    assert tss2.CC.closed_loop_accel and tss2.CC.brake_ff_gain == 1.0

  def test_reaches_requested_braking(self):
    for v0, target in ((7.0, -1.0), (11.0, -2.0)):
      out = drive(make_ci(CAR.TOYOTA_CAMRY), ramp_hold(target), v0, 4.0)
      settled = [a for t, r, a, s in out if t >= 3.5]
      assert min(settled) <= 0.85 * target, f"from {v0} m/s asked {target}, got {min(settled):.2f}"
      # never brakes much harder than asked
      assert min(a - r for t, r, a, s in out) > -0.3

  def test_before_fix_under_brakes(self):
    # the same plant with the raw request (the old non-TSS2 path) settles near the plant gain: the reported problem
    out = drive(make_ci(CAR.TOYOTA_CAMRY), ramp_hold(-2.0), 11.0, 4.0, raw=True)
    assert min(a for t, r, a, s in out if t >= 3.5) > 0.8 * -2.0

  def test_gas_no_overshoot(self):
    out = drive(make_ci(CAR.TOYOTA_CAMRY), ramp_hold(1.0, 1.0), 5.0, 4.0)
    assert max(a - r for t, r, a, s in out) < 0.3
    assert max(a for t, r, a, s in out if t >= 3.0) > 0.85

  def test_sent_within_limits(self):
    ci = make_ci(CAR.TOYOTA_CAMRY)
    out = drive(ci, ramp_hold(-3.5, 1.0), 11.0, 3.0)
    assert min(s for t, r, a, s in out) >= ci.CC.params.ACCEL_MIN - 1e-3

  def test_small_requests_unchanged(self):
    # near zero and on the gas side the request goes out as is: no hunting across zero (owner's drive d72 click)
    import math
    req = lambda t: 0.15 * math.sin(2 * math.pi * 0.7 * t) + 0.3 * (t > 2.0)  # noqa: E731
    out = drive(make_ci(CAR.TOYOTA_CAMRY), req, 5.0, 4.0)
    assert max(abs(s - r) for t, r, a, s in out if t > 0.1) < 0.02

  def test_never_gas_while_braking_requested(self):
    out = drive(make_ci(CAR.TOYOTA_CAMRY), ramp_hold(-0.8, 0.5), 8.0, 4.0)
    assert max(s for t, r, a, s in out if r <= -0.2) <= 0.0

  def test_zero_crossings_not_increased(self):
    import math
    req = lambda t: -0.15 + 0.2 * math.sin(2 * math.pi * 0.4 * t)  # noqa: E731
    out = drive(make_ci(CAR.TOYOTA_CAMRY), req, 5.0, 10.0)
    assert _crossings([s for t, r, a, s in out]) <= _crossings([r for t, r, a, s in out]) + 1

  def test_no_brake_jab_after_gas_override(self):
    # route 00000d76 24:53: driver let off the gas at 5 mph while the car was still accelerating; on re-engaging the
    # loop saw a large predicted error and sent -2.77 for a -0.79 plan. The correction now eases in over 1 s.
    ci = make_ci(CAR.TOYOTA_CAMRY)
    v, a, sent, now, sends_after = 2.2, 0.0, 0.0, 0, []
    for k in range(int(3.0 / DT_CTRL)):
      t = k * DT_CTRL
      active = t >= 1.0
      cc = structs.CarControl()
      cc.enabled = True
      cc.longActive = active
      cc.orientationNED = [0., 0., 0.]
      cc.actuators.accel = -0.7 if active else 0.0
      cc.actuators.longControlState = LongCtrlState.pid if active else LongCtrlState.off
      ci.CS.out.vEgo, ci.CS.out.aEgo = v, a
      ci.CS.out.cruiseState.enabled = True
      ci.CS.gvc = a
      ci.CS.pcm_acc_status = 8
      _, sends = ci.apply(cc.as_reader(), structs.CarControlSP(), now)
      s = accel_sent(sends)
      sent = s if s is not None else sent
      if not active:
        a += DT_CTRL / 0.3 * (0.9 - a)            # driver's gas: accelerating
      else:
        a += DT_CTRL / TAU * (plant_gain(v, sent) * sent - a)
        if t < 2.0:
          sends_after.append(sent)
      v = max(0.0, v + a * DT_CTRL)
      now += int(DT_CTRL * 1e9)
    assert min(sends_after) > -0.7 * 1.25 - 0.5, min(sends_after)
    assert sends_after[-1] < -0.7                  # still braking at least as asked once the loop is back
