#!/usr/bin/env python3
from opendbc.can import CANParser
from opendbc.car import Bus
from opendbc.car.structs import RadarData
from opendbc.car.toyota.values import CAR, DBC, ToyotaFlags
from opendbc.car.interfaces import RadarInterfaceBase
from opendbc.sunnypilot.car.toyota.values import CUT_IN_TRACK_ID_BASE, ToyotaFlagsSP

# TSS-P Camry (no 0x210 track list): the radar's own in-path target, 0x680 on bus 1 at 10 Hz, little-endian.
# Validated against the camera lead on the owner's 2018 Camry (4 drives): distance from the front bumper,
# lateral already left-positive, and the target's road speed (bits 31-41, offset 1024, 0.075 m/s; d72: within 0.57 m/s
# of the distance slope, no offset). Closing speed = target speed - own speed (SPEED, 0xB4 bus 0); if that is
# missing, the slope of distance over the last 0.6 s.
# 0x681 (same layout) is the next car beyond that target: on 3 drives (d74-d76) it was always farther (median 16-33 m),
# within ~0.4 m laterally and at the same speed, and each time the lead left (15/15) the new 0x680 distance was the
# previous 0x681 distance. It is published as a second point; when 0x680 jumps to where 0x681 was, 0x680 takes over
# 0x681's track id and history, so radard keeps tracking that car instead of starting a new track.
INPATH_ADDR = 0x680
NEXT_ADDR = 0x681
SPEED_ADDR = 0xB4
SPEED_TIMEOUT = 0.5         # s
INPATH_MIN_SAMPLES_SPEED = 2
INPATH_SLOPE_WINDOW = 0.6   # s
INPATH_MIN_SAMPLES = 5
INPATH_TIMEOUT = 0.35       # s without a valid frame: drop the point
INPATH_JUMP = 3.0           # m between frames: a different target, new track
INPATH_MAX_VREL = 30.0      # m/s

# 0x682 / 0x684: left lane, near / ahead; 0x683 / 0x685: right lane. Same layout. Bits 0-5 are the radar's own id for a car and
# stay with it when it moves from a side slot to the in-path one, so a car cutting in is one track all the way.
RADAR_CAR_ADDRS = range(0x680, 0x686)
RADAR_CAR_JUMP = 4.0        # m between frames: the radar gave the id to another car


def decode_inpath(dat: bytes):
  r = int.from_bytes(dat[:8].ljust(8, b'\x00'), 'little')
  if not ((r >> 60) & 1 and (r >> 62) & 1):
    return None
  d_rel = ((r >> 8) & 0x7FF) * 0.0625
  lat = (r >> 20) & 0x7FF
  y_rel = (lat - 2048 if lat & 0x400 else lat) * 0.015   # neighbouring lanes sit at 3.4 m; camera lead fit 0.0150-0.0152 (d98)
  v_target = (((r >> 31) & 0x7FF) - 1024) * 0.075
  return d_rel, y_rel, v_target


def decode_radar_id(dat: bytes) -> int:
  return dat[0] & 0x3F


def decode_speed(dat: bytes) -> float:
  return ((dat[5] << 8) | dat[6]) * 0.01 / 3.6   # m/s


def uses_inpath_target(CP, CP_SP) -> bool:
  return (bool(CP_SP.flags & ToyotaFlagsSP.INPATH_RADAR_TARGET) and bool(CP_SP.flags & ToyotaFlagsSP.SMART_DSU) and
          CP.carFingerprint == CAR.TOYOTA_CAMRY and CP.openpilotLongitudinalControl)


class _Target:
  def __init__(self):
    self.hist: list[tuple[float, float]] = []
    self.last_t = -1.0
    self.y = 0.0
    self.v_target = 0.0
    self.track_id = -1
    self.prev: tuple[int, list[tuple[float, float]], float] | None = None

  def reset(self):
    self.hist = []
    self.last_t = -1.0


def _create_radar_can_parser(CP):
  if CP.flags & ToyotaFlags.TSS2:
    RADAR_A_MSGS = list(range(0x180, 0x190))
    RADAR_B_MSGS = list(range(0x190, 0x1a0))
  else:
    RADAR_A_MSGS = list(range(0x210, 0x220))
    RADAR_B_MSGS = list(range(0x220, 0x230))

  messages = [(addr, 20) for addr in RADAR_A_MSGS + RADAR_B_MSGS] + [('STATUS_MSG', 10)]

  return CANParser(DBC[CP.carFingerprint][Bus.radar], messages, 1)


class RadarInterface(RadarInterfaceBase):
  def __init__(self, CP, CP_SP):
    super().__init__(CP, CP_SP)

    if CP.flags & ToyotaFlags.TSS2:
      self.RADAR_A_MSGS = list(range(0x180, 0x190))
      self.RADAR_B_MSGS = list(range(0x190, 0x1a0))
    else:
      self.RADAR_A_MSGS = list(range(0x210, 0x220))
      self.RADAR_B_MSGS = list(range(0x220, 0x230))

    self.valid_cnt = {key: 0 for key in self.RADAR_A_MSGS}

    self.inpath = uses_inpath_target(CP, CP_SP)
    self.targets = {INPATH_ADDR: _Target(), NEXT_ADDR: _Target()}
    self.radar_cars: dict[int, tuple[int, float, float, float, float]] = {}   # radar id -> track id, time, dRel, yRel, speed
    self.radar_car_cnt = 0
    self.ego_speed = 0.0
    self.ego_speed_t = -1.0
    self.inpath_now: float | None = None

    self.rcp = None if (CP.radarUnavailable or self.inpath) else _create_radar_can_parser(CP)
    self.trigger_msg = self.RADAR_B_MSGS[-1]

  def update(self, can_strings):
    if not self.inpath:
      return super().update(can_strings)

    now = None
    for nanos, frames in can_strings:
      now = nanos * 1e-9
      for addr, dat, src in frames:
        if src == 1 and addr in self.targets:
          self._inpath_frame(addr, now, decode_inpath(dat))
        if src == 1 and addr in RADAR_CAR_ADDRS:
          self._radar_car_frame(now, decode_radar_id(dat), decode_inpath(dat))
        elif src == 0 and addr == SPEED_ADDR and len(dat) >= 7:
          self.ego_speed = decode_speed(dat)
          self.ego_speed_t = now
    if now is not None:
      self.inpath_now = now

    # publish at 20 Hz like the base class (radard and the radarTracks rate check expect it)
    self.frame += 1
    if self.frame % 5 != 0:
      return None
    ret = RadarData()
    pts = []
    for addr in (INPATH_ADDR, NEXT_ADDR):   # the lead target first
      tg = self.targets[addr]
      if now is not None and tg.last_t >= 0 and now - tg.last_t > INPATH_TIMEOUT:
        tg.reset()
      pt = self._inpath_point(tg)
      if pt is not None:
        pts.append(pt)
    ret.points = pts + self._radar_car_points()
    return ret

  def _radar_car_frame(self, t, radar_id, meas):
    if meas is None:
      return
    d_rel, y_rel, v_target = meas
    old = self.radar_cars.get(radar_id)
    if old is None or t - old[1] > INPATH_TIMEOUT or abs(d_rel - old[2]) > RADAR_CAR_JUMP:
      self.radar_car_cnt += 1
      track_id = CUT_IN_TRACK_ID_BASE + self.radar_car_cnt
    else:
      track_id = old[0]
    self.radar_cars[radar_id] = (track_id, t, d_rel, y_rel, v_target)

  def _radar_car_points(self):
    now = self.inpath_now
    if now is None:
      return []
    self.radar_cars = {k: c for k, c in self.radar_cars.items() if now - c[1] <= INPATH_TIMEOUT}
    if self.ego_speed_t < 0 or now - self.ego_speed_t >= SPEED_TIMEOUT:
      return []
    pts = []
    for track_id, _, d_rel, y_rel, v_target in self.radar_cars.values():
      pt = RadarData.RadarPoint()
      pt.trackId, pt.dRel, pt.yRel = track_id, d_rel, y_rel
      pt.vRel = max(-INPATH_MAX_VREL, min(INPATH_MAX_VREL, v_target - self.ego_speed))
      pts.append(pt)
    return pts

  def _inpath_frame(self, addr, t, meas):
    tg = self.targets[addr]
    if meas is None:
      tg.reset()
      return
    d_rel, y_rel, v_target = meas
    tg.v_target = v_target
    if tg.hist and abs(d_rel - tg.hist[-1][1]) > INPATH_JUMP:
      if addr == NEXT_ADDR:
        tg.prev = (tg.track_id, tg.hist, tg.last_t)   # 0x681 may move on before 0x680 arrives at its old place
      tg.hist = []
    if not tg.hist:
      handed = self._next_car_at(d_rel, t) if addr == INPATH_ADDR else None
      if handed is not None:
        # the lead left and the radar now reports the next car here: keep that car's track and history
        tg.track_id, tg.hist = handed
      else:
        self.track_id += 1
        tg.track_id = self.track_id
    tg.hist.append((t, d_rel))
    tg.hist = [h for h in tg.hist if h[0] > t - INPATH_SLOPE_WINDOW]
    tg.last_t = t
    tg.y = y_rel

  def _next_car_at(self, d_rel, t):
    nxt = self.targets[NEXT_ADDR]
    for track_id, hist, last_t in ((nxt.track_id, nxt.hist, nxt.last_t), nxt.prev or (-1, [], -1.0)):
      if hist and t - last_t < INPATH_TIMEOUT and abs(d_rel - hist[-1][1]) < INPATH_JUMP:
        if hist is nxt.hist:
          nxt.reset()
        nxt.prev = None
        return track_id, list(hist)
    return None

  def _inpath_point(self, tg):
    h = tg.hist
    now = self.inpath_now
    speed_ok = now is not None and self.ego_speed_t >= 0 and now - self.ego_speed_t < SPEED_TIMEOUT
    if speed_ok and len(h) >= INPATH_MIN_SAMPLES_SPEED:
      pt = RadarData.RadarPoint()
      pt.trackId = tg.track_id
      pt.dRel = h[-1][1]
      pt.yRel = tg.y
      pt.vRel = max(-INPATH_MAX_VREL, min(INPATH_MAX_VREL, tg.v_target - self.ego_speed))
      return pt
    if len(h) < INPATH_MIN_SAMPLES:
      return None   # new target: vision only until a closing speed can be estimated
    t0 = h[-1][0]
    ts = [x[0] - t0 for x in h]
    ds = [x[1] for x in h]
    mt, md = sum(ts) / len(ts), sum(ds) / len(ds)
    den = sum((x - mt) ** 2 for x in ts)
    if den <= 0:
      return None
    v_rel = sum((x - mt) * (y - md) for x, y in zip(ts, ds, strict=True)) / den
    pt = RadarData.RadarPoint()
    pt.trackId = tg.track_id
    pt.dRel = ds[-1]
    pt.yRel = tg.y
    pt.vRel = max(-INPATH_MAX_VREL, min(INPATH_MAX_VREL, v_rel))
    return pt

  def _update(self, rcp, updated_messages):
    ret = RadarData()
    if not rcp.can_valid:
      ret.errors.canError = True

    if rcp.vl['STATUS_MSG']['RADAR_STATUS'] != 1 or rcp.vl['STATUS_MSG']['RADAR_PRE_FAULT'] != 0:
      ret.errors.radarUnavailableTemporary = True

    for ii in sorted(updated_messages):
      if ii in self.RADAR_A_MSGS:
        cpt = rcp.vl[ii]

        if cpt['LONG_DIST'] >= 255 or cpt['NEW_TRACK']:
          self.valid_cnt[ii] = 0    # reset counter
        if cpt['VALID'] and cpt['LONG_DIST'] < 255:
          self.valid_cnt[ii] += 1
        else:
          self.valid_cnt[ii] = max(self.valid_cnt[ii] - 1, 0)

        score = rcp.vl[ii+16]['SCORE']
        # print ii, self.valid_cnt[ii], score, cpt['VALID'], cpt['LONG_DIST'], cpt['LAT_DIST']

        # radar point only valid if it's a valid measurement and score is above 50
        if cpt['VALID'] or (score > 50 and cpt['LONG_DIST'] < 255 and self.valid_cnt[ii] > 0):
          if ii not in self.pts or cpt['NEW_TRACK']:
            self.pts[ii] = RadarData.RadarPoint()
            self.pts[ii].trackId = self.track_id
            self.track_id += 1
          self.pts[ii].dRel = cpt['LONG_DIST']  # from front of car
          self.pts[ii].yRel = -cpt['LAT_DIST']  # in car frame's y axis, left is positive
          self.pts[ii].vRel = cpt['REL_SPEED']
        else:
          if ii in self.pts:
            del self.pts[ii]

    ret.points = list(self.pts.values())
    return ret
