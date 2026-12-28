"""Camry (Toyota, openpilot long): move up with the car ahead while queued, keeping the gap we stopped at.

The planner takes the lowest of three accels (MPC lead/cruise, plain cruise, the driving model's own e2e) and stops
whenever any of them says stop. Stopped behind a car, two things hold us: the driving model keeps its stop flag at a red
light, and the MPC wants its own standstill gap (about 6 m), which is larger than the gap the car usually stops at.
Route 00000d7a at 34:37-34:50: stopped 5 m behind a radar lead at a red, the lead crept to 20 m over 9 s, the planner
held -2.0 until the driver pressed the gas. The owner wants the car to move up with the queue and keep the gap it had
when it pulled up (owner's words: the gap we have when we pull up behind somebody is the one to keep).

CreepFollow records that gap (stop_gap, never less than MIN_GAP) once the car has been fully stopped for STOP_TIME behind a
radar-confirmed lead closer than ARM_GAP. Then, while the car ahead moves up slowly (under LEAD_GO), it follows at walking pace:
  * starts only when the gap has grown more than START_GAP past stop_gap (radar noise and a car settling do not move us);
  * aims to end stopped at stop_gap, braking STOP_MARGIN early, at no more than CREEP_SPEED and CREEP_ACCEL. Its speed is
    the speed it could still stop from at END_DECEL if the car ahead stopped dead, after the Toyota's BRAKE_DELAY.
Road check, route 00000d7b 25.9-29.2 (first version): final gaps 1.8 to 7.0 m, driver braked once. It approached at
lead speed + a stopping term (up to 2 m/s), the radar's lead speed lagged a lead that was already slowing, the car's
~0.8 s brake delay was not allowed for, and one stopped gap was only 2.4 m. Hence the slower cap, the brake-delay
prediction with the lead assumed able to stop, the larger START_GAP and the MIN_GAP floor.
  * finishes with a controlled stop (END_DECEL, or harder if the model asks) when the lead leaves the radar, the lead
    speeds up past LEAD_GO (green light or a turn), the model asks for real braking (MODEL_BRAKE_MOVING: something it
    sees), or MAX_TRAVEL is used up; if the lead is going and the model is asking to go too, it hands straight back;
  * the brake pedal or a disengage ends it at once and it needs a new full stop behind a car to start again.
While it runs it replaces both the MPC and the model candidates (the MPC would otherwise hold the car at its 6 m), so
it only ever runs below CREEP_SPEED, toward a gap this car already chose, behind a car the radar has confirmed.
The Toyota's own pre-collision system is untouched, and the driver supervises as always.

Road check, route 00000d7d 24:59-25:38 (second version): crawling ~1 mph 6.2 m behind a car rolling forward, the model
stopped us for the red while the car rolled on to 18 m, so the gap at the stop (12 m) was past ARM_GAP and creep never
armed; the radar also dropped the car after it had stood still a few seconds (vision-only lead at 12.9 m for 15 s).
Hence:
  * a car we were following within ARM_GAP in the last FOLLOW_MEMORY s may be up to FAR_ARM_GAP away once we have
    stopped; the gap to close to is then the closest gap we had behind it then (never below MIN_GAP). A car we never
    followed that close (e.g. one waiting across the intersection) never arms it;
  * the lead must be radar-confirmed once, while it stays the lead without a break; after that a radar dropout is
    bridged with the last radar reading for RADAR_HOLD s, then the camera's distance is used (it read 12.9 m for the
    car the radar had at 18 m: short, so we stop early rather than late);
  * MAX_TRAVEL 20 m so the longer close-up fits in one creep.

Route 00000d94 4:52 (Chronos 1.1): the model stopped us 15.2 m behind a car we had followed to a red light, and keeping
that gap is not what the owner wants. The radar track was dropped as the lead at the same moment: standing still, the
camera read about 8 m, too far from the radar's 15.2 m to be matched. Hence the close-up:
  * stopped CLOSE_FROM to CLOSE_MAX behind (last radar reading), the gap to close to becomes CLOSE_GAP;
  * only behind a car the radar saw moving ahead of us while we were moving too, and that was not swapped for another
    since. A car already standing there, e.g. across the intersection, never counts: at a red we must stay at the line;
  * only once both cars have stood still for CLOSE_WAIT with the model barely braking (CLOSE_MODEL). Held by the light
    itself, Chronos asks for -0.4 to -0.5 at rest, behind a car about -0.14 (Cheddar: about -0.05 in both cases);
  * the driver braking, or a disengage, cancels it: that gap is the driver's choice;
  * the distance used while moving is unchanged (the shorter of the two while they disagree), so it may stop early.
Any creep: a lead that is suddenly TRACK_JUMP farther than the one we had is another car (ours left through the light and
this one stands beyond it), not ours rolling on. It ends the queue, or stops us if we are already moving.
"""
import math

ARM_GAP = 10.0  # m: stopped closer than this behind the lead (queued, not waiting far back)
FAR_ARM_GAP = 25.0  # m: or this close behind a car we followed within ARM_GAP in the last FOLLOW_MEMORY s (00000d7d)
FOLLOW_MEMORY = 15.0  # s
RADAR_HOLD = 1.0  # s a radar dropout is bridged with the last radar reading before the camera's distance is used
STOP_TIME = 1.0  # s stopped behind such a lead before creep can start
STOPPED_SPEED = 0.1  # m/s
START_GAP = 1.5  # m the gap must grow past the stopped gap before we move (fewer, longer moves)
MIN_GAP = 3.5  # m: never hold a gap shorter than this, even if the car pulled up closer (route 00000d7b: 2.4 m)
LEAD_GO = 4.0  # m/s (9 mph): a lead faster than this is driving off, not creeping (route 00000d7a creep: up to 2.8)
CREEP_SPEED = 1.0  # m/s (2.2 mph); route 00000d7b reached 1.3 m/s on a slowing lead and stopped 1.8 m behind it
CREEP_ACCEL = 0.5  # m/s^2
CREEP_BRAKE = -2.0  # m/s^2: the most braking the gap follower itself asks for
BRAKE_DELAY = 0.8  # s: the Toyota (TSS-P + SmartDSU) starts braking about this long after it is asked
STOP_MARGIN = 0.5  # m: aim this short of the gap; the final stop (longcontrol's stopping ramp) carries us the rest
SPEED_GAIN = 1.0  # 1/s: accel per m/s of speed error
END_DECEL = 1.0  # m/s^2: planned braking to arrive at the gap / to finish
MAX_TRAVEL = 20.0  # m per creep (a new full stop gives a new allowance)
MODEL_BRAKE = -0.5  # m/s^2: the model asking this much braking at standstill keeps us put (route 00000d7a: about -0.1)
MODEL_BRAKE_MOVING = -1.0  # m/s^2: the model asking this much braking while we creep ends the creep
MODEL_GO = 0.5  # m/s^2: lead going and the model asking this much: hand back to the normal planner
DISARM_SPEED = 4.0  # m/s: really driving
CLOSE_FROM = 9.0  # m: a stopped gap longer than this is closed up (normal stops behind a car: 4.6 to 8.8 m)
CLOSE_MAX = 16.0  # m: farther than this we may well be first at the light
CLOSE_GAP = 6.0  # m: the gap to close up to
CLOSE_WAIT = 2.0  # s both cars have stood still
CLOSE_LEAD_STILL = 0.3  # m/s
CLOSE_MODEL = -0.3  # m/s^2
FOLLOWED_SPEED = 2.0  # m/s: we and the car ahead both moved at least this fast while the radar had it
TRACK_JUMP = 3.0  # m: a reading this far from the expected one (radar) or beyond it (camera) is another car


def is_camry_long(CP) -> bool:
  return bool(CP.openpilotLongitudinalControl and CP.brand == "toyota" and CP.carFingerprint == "TOYOTA_CAMRY")


class CreepFollow:
  def __init__(self, dt: float):
    self.dt = dt
    self.reset()

  def reset(self):
    self.stopped_time = 0.0
    self.armed = False
    self.stop_gap = 0.0
    self.moving = False
    self.finishing = False
    self.travel = 0.0
    self.confirmed = False  # the current lead was seen by the radar since it became the lead
    self.radar_age = math.inf
    self.radar_d = 0.0
    self.radar_v = 0.0
    self.follow_age = math.inf  # s since we were behind a confirmed lead within ARM_GAP at low speed
    self.follow_min = math.inf  # closest gap behind it then
    self.followed = False  # the radar saw the current lead moving ahead of us while we were moving
    self.track_d = 0.0  # its last radar distance, carried forward
    self.swapped = False  # the lead has just become another car, farther away
    self.close_time = 0.0

  def _lead(self, v_ego: float, lead_present: bool, lead_radar: bool, lead_d_rel: float, lead_v: float):
    """(ok, gap, lead speed): the radar's reading, a recent one carried forward through a short dropout, or the camera's."""
    self.swapped = False
    if not lead_present:
      self.confirmed = False
      self.followed = False
      self.radar_age = math.inf
      return False, 0.0, 0.0
    self.track_d += (lead_v - v_ego) * self.dt
    self.swapped = self.confirmed and lead_d_rel > self.track_d + TRACK_JUMP
    if self.swapped:
      self.followed = False
    if lead_radar:
      if not self.confirmed or lead_d_rel < self.track_d - TRACK_JUMP:
        self.followed = False
      self.followed = self.followed or (v_ego > FOLLOWED_SPEED and lead_v > FOLLOWED_SPEED)
      self.track_d = lead_d_rel
      self.confirmed = True
      self.radar_age = 0.0
      self.radar_d, self.radar_v = lead_d_rel, lead_v
      return True, lead_d_rel, lead_v
    if self.swapped:
      self.confirmed = False  # the radar has never had this one
    self.radar_age += self.dt
    if self.radar_age <= RADAR_HOLD:
      self.radar_d += (self.radar_v - v_ego) * self.dt
      return self.confirmed, min(self.radar_d, lead_d_rel), self.radar_v
    return self.confirmed, lead_d_rel, lead_v

  def _close_up(self, lead_ok: bool, lead_v: float, a_e2e: float) -> bool:
    """Stopped too far behind the car we followed here."""
    wide = (lead_ok and self.followed and CLOSE_FROM < self.track_d <= CLOSE_MAX and self.stopped_time > 0.0 and
            abs(lead_v) < CLOSE_LEAD_STILL and abs(self.radar_v) < CLOSE_LEAD_STILL and a_e2e > CLOSE_MODEL)
    self.close_time = self.close_time + self.dt if wide else 0.0
    return self.close_time >= CLOSE_WAIT - 1e-6

  def _end(self):
    self.moving = False
    self.finishing = False
    self.armed = False

  def update(self, v_ego: float, lead_present: bool, lead_radar: bool, lead_d_rel: float, lead_v: float,
             brake_pressed: bool, a_e2e: float, e2e_stop: bool) -> tuple[float, bool] | None:
    """Returns (accel, stop) to use for both the MPC and the model candidates, or None to leave the planner alone."""
    lead_ok, lead_d_rel, lead_v = self._lead(v_ego, lead_present, lead_radar, lead_d_rel, lead_v)
    self.stopped_time = self.stopped_time + self.dt if v_ego < STOPPED_SPEED else 0.0
    if lead_ok and lead_d_rel < ARM_GAP and v_ego < DISARM_SPEED:
      self.follow_min = lead_d_rel if self.follow_age > FOLLOW_MEMORY else min(self.follow_min, lead_d_rel)
      self.follow_age = 0.0
    elif lead_ok:
      self.follow_age += self.dt
    else:
      self.follow_age = math.inf

    if brake_pressed or v_ego > DISARM_SPEED:
      if brake_pressed:
        self.follow_age = math.inf  # the driver took over: the next stop sets a fresh gap
        self.followed = False
      self._end()
      return None

    if self.swapped:
      self.follow_age = math.inf
      if not self.moving:
        self._end()
      self.finishing = self.moving

    if not self.moving:
      near = lead_d_rel < ARM_GAP
      far = lead_d_rel < FAR_ARM_GAP and self.follow_age <= FOLLOW_MEMORY
      if self.stopped_time >= STOP_TIME - 1e-6 and lead_ok and (near or far):
        if not self.armed:
          # the gap we pulled up at, or the closer one we had behind this car before it rolled on; kept through the queue
          self.stop_gap = max(min(lead_d_rel, self.follow_min), MIN_GAP)
          self.armed = True
        self.travel = 0.0
      if self._close_up(lead_ok, lead_v, a_e2e):
        self.stop_gap = CLOSE_GAP
        self.armed = True
        self.travel = 0.0
      if not (self.armed and lead_ok and self.stopped_time > 0.0 and lead_v < LEAD_GO and a_e2e > MODEL_BRAKE and
              lead_d_rel - self.stop_gap > START_GAP):
        return None
      self.moving = True

    self.travel += max(v_ego, 0.0) * self.dt
    lead_going = lead_ok and lead_v >= LEAD_GO
    if not self.finishing:
      over = self.travel + v_ego ** 2 / (2.0 * END_DECEL) >= MAX_TRAVEL
      if not lead_ok or lead_going or over or a_e2e < MODEL_BRAKE_MOVING:
        if (lead_going or not lead_ok) and not e2e_stop and a_e2e > MODEL_GO:
          self._end()  # pulling away at green: the normal planner launches
          return None
        self.finishing = True

    if self.finishing:
      a = min(-END_DECEL, a_e2e)
    else:
      # gap once the brakes actually bite (both cars keep their speed for BRAKE_DELAY), less the room we keep
      lead_v_c = min(max(lead_v, 0.0), CREEP_SPEED)
      gap_err = lead_d_rel + (lead_v_c - v_ego) * BRAKE_DELAY - self.stop_gap - STOP_MARGIN
      # the speed we could still stop from at END_DECEL in that room, assuming the car ahead may stop dead
      v_target = min(CREEP_SPEED, math.sqrt(2.0 * END_DECEL * max(gap_err, 0.0)))
      a = min(max(SPEED_GAIN * (v_target - v_ego), CREEP_BRAKE), CREEP_ACCEL)

    stop = v_ego < 0.3 and a < 0.1  # drive_helpers.should_stop: longcontrol takes it to a full stop from here
    if stop and v_ego < STOPPED_SPEED:
      # stopped: at the gap again (stay armed, same stop_gap) or after finishing (needs a fresh stop behind a car)
      if self.finishing:
        self._end()
      self.moving = False
      return None
    return a, stop
