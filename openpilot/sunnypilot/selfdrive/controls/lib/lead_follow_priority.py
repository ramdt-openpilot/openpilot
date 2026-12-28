"""Ram 1500 long: while a tracked lead limits the plan, follow it at the personality's distance.

The planner takes the lowest of three accels: the MPC (lead and cruise), plain cruise, and the driving model's own
(e2e). On the owner's 1500 the e2e accel was the lowest 83% of the time while steadily following a lead (route
00000d67), so the truck hung back at 2.3-3.3 s whatever the personality (MPC: 1.25 / 1.45 s plus 6 m), and stopped
far behind stopped cars.

While a tracked lead is close and not pulling away (lead_is_close), the e2e accel is discounted by up to
E2E_DISCOUNT_MAX. The discount fades out linearly as the model asks for braking between E2E_SOFT and E2E_HARD,
so a model that brakes hard (a cut-in, a red light the lead plan cannot see) is followed in full. The discount
rises over about RISE_TAU and drops at once. The model's stop flag only counts while its discounted accel is
still the lowest. No close lead, or another car: no change.

Follow gap: one per truck distance setting (CarStateSP.followDistanceSetting, 1-4), matched to what factory ACC
holds (ram_dt_t_follow). Named Aggressive / Standard Close / Standard / Relaxed on screen. With the setting unknown, the
relaxed personality gets stock openpilot's 1.75 s (RELAXED_T_FOLLOW; the base uses 1.45 s for standard and relaxed).
"""

E2E_DISCOUNT_MAX = 0.5  # m/s^2
E2E_SOFT = -0.3  # m/s^2: full discount at or above this model accel
E2E_HARD = -1.0  # m/s^2: no discount at or below this model accel
RISE_TAU = 1.0  # s
CLOSE_T = 3.0  # s: a lead within CLOSE_T * vEgo + CLOSE_M ...
CLOSE_M = 25.0  # m
PULL_AWAY = 2.0  # m/s: ... and not faster than vEgo + PULL_AWAY counts as close
RELAXED_T_FOLLOW = 1.75  # s, stock openpilot

# Factory ACC headway (lead distance / speed) per truck setting, steady lead above 45 mph, owner's full logs (doc 07).
RAM_DT_FACTORY_GAPS = (0.99, 1.31, 1.57, 2.03)  # s
RAM_DT_FOLLOW_NAMES = ("Aggressive", "Standard Close", "Standard", "Relaxed")
MPC_STOP_DISTANCE = 6.0  # m, long_mpc.STOP_DISTANCE
T_FOLLOW_MIN = 0.5  # s


def ram_dt_t_follow(setting: int, v_ego: float) -> float | None:
  """MPC follow time giving the factory headway for truck setting 1-4 at this speed; None if the setting is unknown.
  Behind a steady lead the MPC holds t_follow * v + MPC_STOP_DISTANCE, so t_follow = gap - 6 m / v. Floored at
  T_FOLLOW_MIN: below about 27 mph (closest setting) the gap is then a little larger than the factory's."""
  if not 1 <= setting <= 4:
    return None
  return max(RAM_DT_FACTORY_GAPS[setting - 1] - MPC_STOP_DISTANCE / max(v_ego, 1.0), T_FOLLOW_MIN)


def ram_dt_follow_name(setting: int) -> str | None:
  return RAM_DT_FOLLOW_NAMES[setting - 1] if 1 <= setting <= 4 else None


def lead_is_close(present: bool, d_rel: float, v_lead: float, v_ego: float) -> bool:
  return bool(present and d_rel < CLOSE_T * v_ego + CLOSE_M and v_lead < v_ego + PULL_AWAY)


def is_ram_dt_long(CP) -> bool:
  return bool(CP.openpilotLongitudinalControl and CP.brand == "chrysler" and CP.carFingerprint == "RAM_1500_5TH_GEN")


def discount_target(lead_limiting: bool, a_e2e: float) -> float:
  if not lead_limiting:
    return 0.0
  frac = (a_e2e - E2E_HARD) / (E2E_SOFT - E2E_HARD)
  return E2E_DISCOUNT_MAX * min(max(frac, 0.0), 1.0)


class LeadFollowPriority:
  def __init__(self, dt: float):
    self.dt = dt
    self.discount = 0.0

  def reset(self):
    self.discount = 0.0

  def update(self, lead_limiting: bool, a_mpc: float, a_e2e: float, e2e_should_stop: bool) -> tuple[float, bool]:
    """Returns the e2e accel and stop flag to use as the planner's e2e candidate."""
    target = discount_target(lead_limiting, a_e2e)
    alpha = self.dt / (RISE_TAU + self.dt)
    self.discount = min(self.discount, target)  # drop at once
    self.discount += alpha * (target - self.discount)  # rise slowly
    a_eff = a_e2e + self.discount
    stop = e2e_should_stop and (self.discount == 0.0 or a_eff <= a_mpc)
    return a_eff, stop
