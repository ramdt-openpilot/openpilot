"""Ram 1500 long: stopped behind a car, stay stopped until that car actually moves.

Route 00000d8b, 447.5 s: stopped 4.7 m behind a car at a red. The light turned green and the driving model's path and its
forecast of the lead both jumped ahead at once, so the lead plan asked to go (+0.2 to +0.4 m/s^2) while the car ahead was
still standing. The truck let off the brake and rolled first; the lead followed about 0.4 s later. The gap held at
4.5-4.8 m, but only because the lead did go.

LeadGoHold keeps the stop flag while stopped behind a lead within HOLD_GAP until the lead is seen moving (GO_SPEED for
GO_TIME, or GO_GROWTH past the closest gap) or the driver presses the gas or resume. On the owner's truck a standing lead
read at most 0.06 m/s (10 stops, 4 drives). It only ever adds a stop: it never asks to go. If the lead stands still again
before we have moved, the hold comes back, measured from the new gap (route 00000d8e, 1137-1149 s: the lead crept 2 m up
at the red and stood; the hold must not stay released because the gap is now larger than the old closest one).
"""

STOPPED_SPEED = 0.3  # m/s, as the planner's own should_stop
STOP_TIME = 0.5  # s stopped before the hold arms (the normal stop finishes first)
HOLD_GAP = 10.0  # m: queued behind it, not a car across the intersection
GO_SPEED = 0.3  # m/s
GO_TIME = 0.1  # s the lead must be moving (two planner frames)
GO_GROWTH = 1.5  # m the gap may grow past the closest gap at this stop (camera distance wandered up to 0.8 m)
LEAD_LOST = 0.5  # s a missing lead is bridged
STILL_SPEED = 0.1  # m/s
STILL_TIME = 1.0  # s the lead stands again before the hold comes back


class LeadGoHold:
  def __init__(self, dt: float):
    self.dt = dt
    self.reset()

  def reset(self):
    self.stopped_time = 0.0
    self.moving_time = 0.0
    self.still_time = 0.0
    self.lost_time = 0.0
    self.gap: float | None = None  # closest gap at this stop; None: not behind a car
    self.released = False

  def update(self, v_ego: float, lead_present: bool, d_rel: float, v_lead: float, driver_go: bool) -> bool:
    """True while the truck should stay stopped."""
    if v_ego >= STOPPED_SPEED or driver_go:
      self.reset()
      self.released = driver_go
      return False
    self.stopped_time += self.dt

    if lead_present and (self.gap is not None or d_rel < HOLD_GAP):
      self.lost_time = 0.0
      self.gap = d_rel if self.gap is None else min(self.gap, d_rel)
      self.moving_time = self.moving_time + self.dt if v_lead > GO_SPEED else 0.0
      self.still_time = self.still_time + self.dt if v_lead < STILL_SPEED else 0.0
      if self.released:
        if self.still_time >= STILL_TIME - 1e-6 and d_rel < HOLD_GAP:
          self.released = False
          self.gap = d_rel
      elif self.moving_time >= GO_TIME - 1e-6 or d_rel > self.gap + GO_GROWTH:
        self.released = True
        self.still_time = 0.0
    elif self.gap is not None:
      self.lost_time += self.dt
      if self.lost_time > LEAD_LOST:
        self.gap = None  # the car has left

    return self.gap is not None and not self.released and self.stopped_time >= STOP_TIME - 1e-6
