"""
Toyota Camry long: the car's drive mode button (Eco / Normal / Sport) sets how firmly openpilot speeds up.

The car follows openpilot's accel request the same way in every mode (route 00000d7a), so on its own the button does
nothing to openpilot. Owner: Eco a little lighter, Normal the everyday midpoint, Sport the firmest. Modelled on
FrogPilot's "map acceleration to drive mode" (frogpilot/controls/lib/frogpilot_acceleration.py, Oct 2026):

  * Eco: FrogPilot's Eco cap on the accel request, as is (A_CRUISE_MAX_VALS_ECO).
  * Normal: a cap about midway between Eco and openpilot's old cap table. Without one, the clear-road lift
    (camry_accel.py) asked for up to 1.5 m/s^2 at 40-50 mph, the gearbox kicked down and then held the low gear
    (route 00000d87 12:16 4,270 rpm, 25:08 5,832 rpm). Every kickdown past 3,000 rpm in 5 drives came from a request of
    0.8 or more; this cap is under each of them. Sport has no cap, and the driver's own gas is never limited.
  * Sport: FrogPilot maps Sport to "Sport+", which only lifts a speed-based accel cap. This planner (newer openpilot)
    has no such cap (the old cap table became J_CRUISE_VALS, the cruise law's build-up rate), so a lifted cap would
    change nothing here. Sport instead uses FrogPilot's Sport table (A_CRUISE_MAX_VALS_SPORT) as the cruise law's
    build-up rate and makes the clear-road lift (camry_accel.py) SPORT_LIFT_SCALE stronger.

Braking is the same in every mode: nothing here lowers a negative request or changes how fast braking builds.
Mode unknown (0, other cars, older logs) means Normal.
"""
import numpy as np

UNKNOWN, ECO, NORMAL, SPORT = 0, 1, 2, 3

# FrogPilot's speed breakpoints, m/s (0, 11, 22, 34, 45, 56, 89 mph)
MODE_BP = [0.0, 5.0, 10.0, 15.0, 20.0, 25.0, 40.0]
ECO_MAX_ACCEL = [1.4, 1.3, 1.0, 0.7, 0.6, 0.5, 0.4]  # m/s^2, FrogPilot A_CRUISE_MAX_VALS_ECO
NORMAL_MAX_ACCEL = [1.5, 1.4, 1.1, 0.85, 0.7, 0.6, 0.5]  # m/s^2
MAX_ACCEL = {ECO: ECO_MAX_ACCEL, NORMAL: NORMAL_MAX_ACCEL, UNKNOWN: NORMAL_MAX_ACCEL}
SPORT_J_CRUISE = [3.0, 2.5, 2.0, 1.5, 1.0, 0.8, 0.6]  # m/s^3, FrogPilot A_CRUISE_MAX_VALS_SPORT as a build-up rate
SPORT_LIFT_SCALE = 1.3
CAP_RELEASE_RATE = 1.0  # m/s^3: a lower cap (switching mode while speeding up) comes in at this rate, not as a step


class CamryDriveMode:
  def __init__(self, dt: float):
    self.dt = dt
    self.cap = None  # the cap in force, m/s^2; None when there is none (Sport)

  def reset(self):
    self.cap = None

  @staticmethod
  def j_cruise_up(mode: int, v_ego: float) -> float | None:
    """How fast the cruise law may build up accel, or None for the stock rate."""
    if mode == SPORT:
      return float(np.interp(v_ego, MODE_BP, SPORT_J_CRUISE))
    return None

  @staticmethod
  def lift_scale(mode: int) -> float:
    return SPORT_LIFT_SCALE if mode == SPORT else 1.0

  def limit(self, mode: int, v_ego: float, a_target: float, a_prev: float) -> float:
    """The final accel request with the mode's cap applied (positive requests only)."""
    if mode not in MAX_ACCEL:
      self.cap = None
      return a_target
    target_cap = float(np.interp(v_ego, MODE_BP, MAX_ACCEL[mode]))
    if self.cap is None:
      self.cap = max(target_cap, a_prev)  # start from where the request already is
    self.cap = max(target_cap, self.cap - CAP_RELEASE_RATE * self.dt) if target_cap < self.cap else target_cap
    if a_target <= 0.0:
      return a_target
    return min(a_target, self.cap)
