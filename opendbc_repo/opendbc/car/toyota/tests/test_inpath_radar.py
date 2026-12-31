"""Camry TSS-P in-path radar target (0x680): decoder, gating, and a replay against the camera lead.

Fixture: 33 s of the owner's 2018 Camry (route d71) approaching a car slowing to a stop; raw 0x680 frames plus the
camera lead (x, yRel = -y, closing speed) at the same times. Distances and speeds only.
"""
import csv
import os
from types import SimpleNamespace

from opendbc.car.toyota.interface import CarInterface
from opendbc.car.toyota.radar_interface import RadarInterface, decode_inpath, uses_inpath_target
from opendbc.car.toyota.values import CAR
from opendbc.sunnypilot.car.toyota.values import CUT_IN_TRACK_ID_BASE, ToyotaFlagsSP

FIXTURE = os.path.join(os.path.dirname(__file__), "data", "camry_inpath_680_d71.csv")
RADAR_TO_CAMERA = 1.52


def encode_inpath(d_rel, y_rel, valid=True, v_target=None):
  lat = round(y_rel / 0.015) & 0x7FF
  r = (round(d_rel / 0.0625) & 0x7FF) << 8 | lat << 20
  if v_target is not None:
    r |= (round(v_target / 0.075) + 1024) << 31
  if valid:
    r |= 1 << 60 | 1 << 62
  return r.to_bytes(8, 'little')


def make_params(car=CAR.TOYOTA_CAMRY, smart_dsu=True, flag=True):
  fingerprints = {b: ({0x2FF: 8} if smart_dsu and b == 0 else {}) for b in range(7)}
  cp = CarInterface.get_params(car, fingerprints, [], alpha_long=True, is_release=False, docs=False)
  cp_sp = CarInterface.get_params_sp(cp, car, fingerprints, [], alpha_long=True, is_release_sp=False, docs=False)
  if flag:
    cp_sp.flags |= ToyotaFlagsSP.INPATH_RADAR_TARGET.value
  return cp, cp_sp


def encode_speed(v_ms):
  raw = round(v_ms * 3.6 / 0.01)
  return bytes([0, 0, 0, 0, 0, (raw >> 8) & 0xFF, raw & 0xFF, 0])


def run(ri, frames, seconds, speed_frames=None, next_frames=None, next_first=False):
  """frames: {time_s: bytes} of 0x680; next_frames: of 0x681; speed_frames: {time_s: bytes} of 0xB4. 100 Hz like card."""
  out = []
  first = 0x681 if next_first else 0x680   # which address is processed first when both arrive in the same step
  pending = [(t, 0x680, d) for t, d in frames.items()] + [(t, 0x681, d) for t, d in (next_frames or {}).items()]
  pending.sort(key=lambda x: (x[0], x[1] != first))
  spd = sorted((speed_frames or {}).items())
  for k in range(int(seconds * 100)):
    t = k * 0.01
    batch = []
    while pending and pending[0][0] <= t:
      _, addr, dat = pending.pop(0)
      batch.append((addr, dat, 1))
    while spd and spd[0][0] <= t:
      batch.append((0xB4, spd.pop(0)[1], 0))
    rd = ri.update([(int(t * 1e9), batch)])
    if rd is not None:
      # lead points only; TestSideLaneCars has the others
      out.append((t, SimpleNamespace(points=[p for p in rd.points if p.trackId < CUT_IN_TRACK_ID_BASE])))
  return out


class TestInpathRadar:
  def test_decode(self):
    d, y, _ = decode_inpath(encode_inpath(20.5, -1.2))
    assert (d, y) == (20.5, -1.2)
    assert abs(decode_inpath(encode_inpath(20.5, 0.0, v_target=12.3))[2] - 12.3) < 0.04
    assert abs(decode_inpath(encode_inpath(20.5, 0.0, v_target=0.0))[2]) < 0.04
    assert decode_inpath(encode_inpath(20.5, 0.8, valid=False)) is None

  def test_gating(self):
    assert uses_inpath_target(*make_params())
    assert not uses_inpath_target(*make_params(flag=False))
    assert not uses_inpath_target(*make_params(smart_dsu=False))      # no openpilot long without the SmartDSU
    assert not uses_inpath_target(*make_params(car=CAR.TOYOTA_COROLLA))
    # off: unchanged empty radar data at 20 Hz
    ri = RadarInterface(*make_params(flag=False))
    out = run(ri, {0.05 * i: encode_inpath(30, 0) for i in range(20)}, 1.0)
    assert len(out) == 20 and all(len(rd.points) == 0 for _, rd in out)

  def test_closing_speed_and_timeout(self):
    ri = RadarInterface(*make_params())
    # target 40 m ahead closing at 5 m/s, 10 Hz, then the radar stops reporting at 2 s
    frames = {0.1 * i: encode_inpath(40 - 5 * 0.1 * i, 0.4) for i in range(21)}
    out = run(ri, frames, 3.0)
    assert 58 <= len(out) <= 61                      # 20 Hz
    pts = [(t, rd.points[0]) for t, rd in out if rd.points]
    assert pts[0][0] >= 0.4                          # no point until a closing speed can be estimated
    for _, p in pts:
      assert abs(p.vRel + 5.0) < 0.3 and abs(p.yRel - 0.4) < 0.05
    assert not any(rd.points for t, rd in out if t > 2.0 + 0.4)  # dropped after the timeout

  def test_target_switch_new_track(self):
    ri = RadarInterface(*make_params())
    frames = {0.1 * i: encode_inpath(30.0, 0) for i in range(10)}
    frames.update({1.0 + 0.1 * i: encode_inpath(15.0, 0) for i in range(10)})
    pts = [rd.points[0] for _, rd in run(ri, frames, 2.0) if rd.points]
    ids = sorted({p.trackId for p in pts})
    assert len(ids) == 2
    assert all(abs(p.vRel) < 0.5 for p in pts)       # no false 150 m/s closing from the jump

  def test_replay_matches_camera(self):
    frames, speeds, cam = {}, {}, []
    with open(FIXTURE) as f:
      for row in csv.DictReader(f):
        t = float(row['t'])
        if row['kind'] == '680':
          frames[t] = bytes.fromhex(row['a'])
        elif row['kind'] == 'b4':
          speeds[t] = bytes.fromhex(row['a'])
        elif float(row['a']) > 0.5:
          cam.append((t, float(row['b']), float(row['c']), float(row['d'])))
    out = run(RadarInterface(*make_params()), frames, max(frames) + 0.1, speeds)
    pts = [(t, rd.points[0]) for t, rd in out if rd.points]
    assert len(pts) > 0.8 * 20 * (max(frames) - 1.0)

    # The camera is the only reference and is itself noisy (+-10 m at 60-90 m), so compare where it is usable (< 45 m).
    # Regression thresholds from this fixture, not a claim of radar accuracy.
    d_ok = v_ok = y_ok = n = 0
    for t, p in pts:
      c = min(cam, key=lambda x: abs(x[0] - t))
      if abs(c[0] - t) > 0.1 or c[1] - RADAR_TO_CAMERA > 45:
        continue
      n += 1
      d_ok += abs(p.dRel - (c[1] - RADAR_TO_CAMERA)) < 4.0
      v_ok += abs(p.vRel - c[3]) < 3.0
      y_ok += abs(p.yRel - c[2]) < 0.75
    assert n > 100
    assert d_ok / n > 0.7, d_ok / n
    assert v_ok / n > 0.75, v_ok / n
    assert y_ok / n > 0.95, y_ok / n

  def test_closing_speed_from_speed_field(self):
    ri = RadarInterface(*make_params())
    # own speed 15 m/s, target doing 10 m/s 40 m ahead: closing -5 m/s straight away, without waiting for a slope
    frames = {0.1 * i: encode_inpath(40 - 0.5 * i, 0.2, v_target=10.0) for i in range(20)}
    speeds = {0.02 * i: encode_speed(15.0) for i in range(100)}
    pts = [(t, rd.points[0]) for t, rd in run(ri, frames, 2.0, speeds) if rd.points]
    assert pts[0][0] < 0.3
    assert all(abs(p.vRel + 5.0) < 0.1 for _, p in pts)

  def test_falls_back_to_slope_without_own_speed(self):
    ri = RadarInterface(*make_params())
    frames = {0.1 * i: encode_inpath(40 - 0.5 * i, 0.2, v_target=10.0) for i in range(20)}
    pts = [(t, rd.points[0]) for t, rd in run(ri, frames, 2.0) if rd.points]
    assert pts[0][0] >= 0.4 and all(abs(p.vRel + 5.0) < 0.3 for _, p in pts)

  def test_next_car_published_as_second_point(self):
    ri = RadarInterface(*make_params())
    lead = {0.1 * i: encode_inpath(20.0, 0.1, v_target=12.0) for i in range(20)}
    nxt = {0.1 * i: encode_inpath(45.0, 0.3, v_target=13.0) for i in range(20)}
    speeds = {0.02 * i: encode_speed(14.0) for i in range(100)}
    out = [rd for _, rd in run(ri, lead, 2.0, speeds, nxt) if len(rd.points) == 2]
    assert len(out) > 20
    for rd in out:
      a, b = rd.points
      assert a.dRel == 20.0 and b.dRel == 45.0          # the lead target first
      assert a.trackId != b.trackId
      assert abs(a.vRel + 2.0) < 0.1 and abs(b.vRel + 1.0) < 0.1

  def test_lead_leaves_next_car_keeps_its_track(self):
    for next_first in (False, True):
      ri = RadarInterface(*make_params())
      lead = {0.1 * i: encode_inpath(20.0, 0.0, v_target=12.0) for i in range(10)}
      nxt = {0.1 * i: encode_inpath(40.0, 0.0, v_target=12.0) for i in range(10)}
      # at 1.0 s the lead turns off: 0x680 now reports the car that was 0x681, and 0x681 a third car farther on
      lead.update({1.0 + 0.1 * i: encode_inpath(40.0, 0.0, v_target=12.0) for i in range(10)})
      nxt.update({1.0 + 0.1 * i: encode_inpath(70.0, 0.0, v_target=12.0) for i in range(10)})
      speeds = {0.02 * i: encode_speed(12.0) for i in range(100)}
      out = run(ri, lead, 2.0, speeds, nxt, next_first=next_first)
      before = [rd for t, rd in out if 0.5 < t < 0.95 and len(rd.points) == 2][-1]
      next_id = before.points[1].trackId
      after = [rd for t, rd in out if t > 1.05]
      assert after and all(rd.points and rd.points[0].dRel == 40.0 for rd in after), next_first
      assert all(rd.points[0].trackId == next_id for rd in after), next_first   # same car, same track
      ids_after = {p.trackId for rd in after for p in list(rd.points)[1:]}
      assert ids_after and next_id not in ids_after                            # the third car is a new track

  def test_unrelated_jump_is_a_new_track(self):
    ri = RadarInterface(*make_params())
    lead = {0.1 * i: encode_inpath(20.0, 0.0, v_target=12.0) for i in range(10)}
    nxt = {0.1 * i: encode_inpath(40.0, 0.0, v_target=12.0) for i in range(20)}
    lead.update({1.0 + 0.1 * i: encode_inpath(10.0, 0.0, v_target=10.0) for i in range(10)})   # a car cuts in at 10 m
    speeds = {0.02 * i: encode_speed(12.0) for i in range(100)}
    out = run(ri, lead, 2.0, speeds, nxt)
    ids_before = {rd.points[0].trackId for t, rd in out if 0.5 < t < 0.95 and rd.points}
    ids_after = {rd.points[0].trackId for t, rd in out if t > 1.25 and rd.points}
    nxt_ids = {p.trackId for t, rd in out for p in list(rd.points)[1:]}
    assert ids_after and not (ids_after & ids_before) and not (ids_after & nxt_ids)


class TestSideLaneCars:
  """0x680-0x685 as cars for the cut-in slowdown: one track id from the side slot to the in-path one, apart from the lead points."""

  @staticmethod
  def side(rd):
    return [p for p in rd.points if p.trackId >= CUT_IN_TRACK_ID_BASE]

  @staticmethod
  def frame(radar_id, d_rel, y_rel, v=20.0):
    dat = bytearray(encode_inpath(d_rel, y_rel, v_target=v))
    dat[0] = (dat[0] & 0xC0) | radar_id
    return bytes(dat)

  def feed(self, frames, seconds, speed=20.0):
    ri, out, pending = RadarInterface(*make_params()), [], sorted(frames, key=lambda f: f[0])
    for k in range(int(seconds * 100)):
      t = k * 0.01
      batch = [(0xB4, encode_speed(speed), 0)]
      while pending and pending[0][0] <= t:
        _, addr, dat = pending.pop(0)
        batch.append((addr, dat, 1))
      rd = ri.update([(int(t * 1e9), batch)])
      if rd is not None:
        out.append((t, rd))
    return out

  def test_same_car_keeps_its_id_from_side_to_in_path(self):
    fr = [(0.1 * i, 0x682 if i < 10 else 0x680, self.frame(9, 20.0, 3.3 - 0.15 * i, 18.0)) for i in range(20)]
    seen = [self.side(rd) for _, rd in self.feed(fr, 2.0)]
    assert {p.trackId for s in seen for p in s} == {CUT_IN_TRACK_ID_BASE + 1}
    assert all(abs(p.vRel + 2.0) < 0.1 for s in seen for p in s)
    assert abs(seen[2][0].yRel - 3.3) < 0.2  # left positive

  def test_reused_id_and_lost_car(self):
    fr = [(0.1 * i, 0x683, self.frame(4, 15.0 if i < 5 else 40.0, -3.3)) for i in range(10)]
    out = self.feed(fr, 2.0)
    assert {p.trackId - CUT_IN_TRACK_ID_BASE for _, rd in out for p in self.side(rd)} == {1, 2}
    assert not self.side(out[-1][1])  # gone after the timeout

  def test_side_cars_do_not_change_the_lead_points(self):
    fr = [(0.1 * i, 0x685, self.frame(4, 15.0, -3.3)) for i in range(10)]
    assert all(len(rd.points) == len(self.side(rd)) for _, rd in self.feed(fr, 1.0))
