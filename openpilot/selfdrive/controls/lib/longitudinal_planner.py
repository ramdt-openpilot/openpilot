#!/usr/bin/env python3
import numpy as np

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log
from opendbc.car.structs import car
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from opendbc.sunnypilot.car.toyota.values import CUT_IN_TRACK_ID_BASE
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, LongitudinalPlanSource, get_T_FOLLOW
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan, should_stop, smooth_value
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.common.swaglog import cloudlog

from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP
from openpilot.sunnypilot.selfdrive.controls.lib.no_lead_buffer import CRUISE_V_EGO_RC, is_ram_hd_long
from openpilot.sunnypilot.selfdrive.controls.lib.lane_change_accel import LaneChangeAccel
from openpilot.sunnypilot.selfdrive.controls.lib.green_go import GoOnGreen
from openpilot.sunnypilot.selfdrive.controls.lib.creep_follow import CreepFollow, is_camry_long
from openpilot.sunnypilot.selfdrive.controls.lib.camry_accel import CamryAccel
from openpilot.sunnypilot.selfdrive.controls.lib.camry_hold_speed import CamryHoldSpeed
from openpilot.sunnypilot.selfdrive.controls.lib.camry_drive_mode import CamryDriveMode
from openpilot.sunnypilot.selfdrive.controls.lib.camry_stop_brake import CamryStopBrake
from openpilot.sunnypilot.selfdrive.controls.lib.camry_lead_brake import CamryLeadBrake
from openpilot.sunnypilot.selfdrive.controls.lib.camry_ease_off import CamryEaseOff
from openpilot.sunnypilot.selfdrive.controls.lib.camry_cut_in import CamryCutIn, lane_center
from openpilot.sunnypilot.selfdrive.controls.lib.lead_go_hold import LeadGoHold
from openpilot.sunnypilot.selfdrive.controls.lib.lead_follow_priority import LeadFollowPriority, is_ram_dt_long, lead_is_close, RELAXED_T_FOLLOW, ram_dt_t_follow

ButtonType = car.CarState.ButtonEvent.Type

J_CRUISE_VALS = [1.6, 1.2, 0.8, 0.6]
J_CRUISE_BP = [0., 10.0, 25., 40.]
A_CRUISE_MIN = -0.5
A_FORCE_DECEL_MIN = -1.2  # unresponsive driver, soft disable
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]
CUT_IN_RADAR_MAX_AGE = 0.25  # s


def get_cruise_accel(v_cruise, v_ego, a_cruise_prev, a_target_prev, dt, a_min=A_CRUISE_MIN, v_ego_error=None, j_up=None):
  # v_ego_error: Ram HD only, a smoothed vEgo for the set-speed error. It keeps the ~1 s error smoothing that branch was
  # tuned with; every other car gets sunnypilot's law, the plain error.
  # j_up: build-up rate for speeding up (Camry Sport mode); slowing keeps the stock rate.
  if v_ego_error is None:
    target_accel = v_cruise - v_ego
  else:
    target_accel = smooth_value(v_cruise - v_ego_error, a_cruise_prev, tau=1.0, dt=dt)
  target_accel = np.clip(target_accel, a_min, ACCEL_MAX)
  j_cruise = np.interp(v_ego, J_CRUISE_BP, J_CRUISE_VALS)
  target_accel = float(np.clip(target_accel, min(a_cruise_prev, a_target_prev) - j_cruise * dt, a_cruise_prev + (j_cruise if j_up is None else j_up) * dt))

  return target_accel


class LongitudinalPlanner(LongitudinalPlannerSP):
  def __init__(self, CP, CP_SP, init_v=0.0, init_a=0.0, dt=DT_MDL):
    self.CP = CP
    self.mpc = LongitudinalMpc(dt=dt)
    LongitudinalPlannerSP.__init__(self, self.CP, CP_SP, self.mpc)
    self.fcw = False
    self.dt = dt
    self.accel_boost = AccelBoost()
    self.curve_speed = CurveSpeed(dt)

    # Ram HD long: pick up speed during an openpilot lane change (second MPC without the old-lane lead)
    self.lane_change_accel = None
    if is_ram_hd_long(self.CP):
      lc_mpc = LongitudinalMpc(dt=dt)
      lc_mpc.fade_stop_distance = self.mpc.fade_stop_distance
      self.lane_change_accel = LaneChangeAccel(lc_mpc, dt)

    # Ram 1500 long: a tracked lead is followed at the personality's distance (lead_follow_priority.py)
    self.lead_follow_priority = LeadFollowPriority(dt) if is_ram_dt_long(self.CP) else None
    if self.lead_follow_priority is not None:
      self.mpc.relaxed_t_follow = RELAXED_T_FOLLOW
    # Ram 1500 long: owner's stop behaviour (model decides / wait for driver / go when clear) and go-on-green (green_go.py)
    self.go_on_green = GoOnGreen(dt) if self.lead_follow_priority is not None else None
    # Ram 1500 long: stopped behind a car, stay stopped until that car moves (lead_go_hold.py)
    self.lead_go_hold = LeadGoHold(dt) if self.lead_follow_priority is not None else None
    # Camry long: move up with the queue behind a radar lead, keeping the gap we stopped at (creep_follow.py)
    self.creep_follow = CreepFollow(dt) if is_camry_long(self.CP) else None
    # Camry long: pick up speed on a clear road when the model's own accel is very gentle (camry_accel.py)
    self.camry_accel = CamryAccel(dt) if is_camry_long(self.CP) else None
    # Camry long: hold the set speed on an open road when the model only drifts (camry_hold_speed.py)
    self.camry_hold_speed = CamryHoldSpeed(dt) if is_camry_long(self.CP) else None
    # Camry long: the drive mode button sets how firmly it speeds up (camry_drive_mode.py)
    self.camry_drive_mode = CamryDriveMode(dt) if is_camry_long(self.CP) else None
    # Camry long: brake earlier and steadier for a stop the model has planned (camry_stop_brake.py)
    self.camry_stop_brake = CamryStopBrake(dt) if is_camry_long(self.CP) else None
    self.camry_lead_brake = CamryLeadBrake(dt) if is_camry_long(self.CP) else None
    # Camry long: off the gas sooner behind a car that pulls away and slows again (camry_ease_off.py)
    self.camry_ease_off = CamryEaseOff(dt) if is_camry_long(self.CP) else None
    if is_camry_long(self.CP):
      self.mpc.relaxed_t_follow = RELAXED_T_FOLLOW  # stock openpilot's; the base gives relaxed the same gap as standard
    # Camry long: ease off early for a car coming over from the next lane (camry_cut_in.py); plannerd adds radarTracks for it
    self.camry_cut_in = CamryCutIn(dt) if is_camry_long(self.CP) else None

    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    # Ram HD: smoothed vEgo for the plain-cruise set-speed error only (see no_lead_buffer.CRUISE_V_EGO_RC)
    self.cruise_v_ego_filter = FirstOrderFilter(init_v, CRUISE_V_EGO_RC, self.dt)
    self.a_cruise = init_a
    self.output_a_target = init_a
    self.output_should_stop = False

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)

  def update(self, sm):
    LongitudinalPlannerSP.update(self, sm)

    v_ego = sm['carState'].vEgo
    personality = sm['selfdriveState'].personality
    v_cruise_kph = min(sm['carState'].vCruise, V_CRUISE_MAX)
    v_cruise = v_cruise_kph * CV.KPH_TO_MS
    a_cruise_min = A_CRUISE_MIN
    if sm['controlsState'].forceDecel:
      v_cruise = 0.0
      a_cruise_min = A_FORCE_DECEL_MIN

    long_control_off = sm['controlsState'].longControlState == LongCtrlState.off

    # Reset current state when not engaged, or user is controlling the speed
    reset_state = long_control_off if self.CP.openpilotLongitudinalControl else not sm['selfdriveState'].enabled
    # PCM cruise speed may be updated a few cycles later, check if initialized
    v_cruise_initialized = sm['carState'].vCruise != V_CRUISE_UNSET
    reset_state = reset_state or not v_cruise_initialized

    if reset_state:
      self.v_desired_filter.x = v_ego
      self.cruise_v_ego_filter.x = v_ego
      self.output_a_target = np.clip(sm['carState'].aEgo, ACCEL_MIN, ACCEL_MAX)
      self.a_cruise = self.output_a_target
      self.accel_boost.reset()
      self.curve_speed.reset()

    # Prevent divergence, smooth in current v_ego
    self.v_desired_filter.x = max(0.0, self.v_desired_filter.update(v_ego))

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (reset_state or sm['carState'].standstill)

    # Get new v_cruise and a_target from Smart Cruise Control and Speed Limit Assist
    prev_output_a_target = self.output_a_target  # the cruise law's lower bound, before update_targets reseeds it
    v_cruise, self.output_a_target = LongitudinalPlannerSP.update_targets(self, sm, self.v_desired_filter.x, self.output_a_target, v_cruise)

    self.mpc.set_weights(prev_accel_constraint, personality=personality)
    if self.lead_follow_priority is not None:
      self.mpc.t_follow_override = ram_dt_t_follow(sm['carStateSP'].followDistanceSetting, v_ego)
    if self.CP.openpilotLongitudinalControl:
      self.mpc.set_cur_state(self.v_desired_filter.x, self.output_a_target)
      self.mpc.update(sm['modelV2'], sm['radarState'], personality=personality)
    else:
      self.mpc.set_cur_state(v_ego, sm['carState'].aEgo)
      self.mpc.update(None, sm['radarState'], personality=personality)

    self.v_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.v_solution)
    self.a_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.a_solution)
    self.j_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC[:-1], self.mpc.j_solution)

    # TODO counter is only needed because radar is glitchy, remove once radar is gone
    self.fcw = self.mpc.crash_cnt > 2 and not sm['carState'].standstill
    if self.fcw:
      cloudlog.info("FCW triggered")

    # Save starting point for next iteration
    a_prev = self.output_a_target

    action_t =  self.CP.longitudinalActuatorDelay + DT_MDL
    output_a_target_mpc = get_accel_from_plan(self.v_desired_trajectory, self.a_desired_trajectory, CONTROL_N_T_IDX,
                                              action_t=action_t)
    output_should_stop_mpc = should_stop(v_ego, output_a_target_mpc)
    curve_offset = self.curve_speed.update(sm['modelV2'], sm['vehicleParameters'].roll)
    output_a_target_e2e = sm['modelV2'].action.desiredAcceleration + curve_offset
    output_should_stop_e2e = sm['modelV2'].action.shouldStop

    cruise_v_ego = self.cruise_v_ego_filter.update(v_ego) if self.no_lead_buffer else None
    drive_mode = sm['carStateSP'].driveMode if self.camry_drive_mode is not None else 0
    j_up = CamryDriveMode.j_cruise_up(drive_mode, v_ego)
    self.a_cruise = get_cruise_accel(v_cruise, self.v_desired_filter.x if cruise_v_ego is None else v_ego, self.a_cruise,
                                     prev_output_a_target, self.dt, a_cruise_min, cruise_v_ego, j_up)
    cruise_should_stop = should_stop(v_ego, self.a_cruise)

    output_a_target_e2e = self.accel_boost.update(sm, output_a_target_e2e, curve_offset)

    if self.camry_accel is not None:
      if reset_state:
        self.camry_accel.reset()
      model = sm['modelV2']
      output_a_target_e2e = self.camry_accel.update(v_ego, output_a_target_e2e, output_should_stop_e2e, curve_offset,
                                                    model.position.x, model.position.y, model.position.t,
                                                    CamryDriveMode.lift_scale(drive_mode))

    if self.camry_hold_speed is not None:
      if reset_state:
        self.camry_hold_speed.reset()
      model = sm['modelV2']
      lead = sm['radarState'].leadOne
      output_a_target_e2e = self.camry_hold_speed.update(
        v_ego, model.action.desiredAcceleration, output_a_target_e2e, output_should_stop_e2e,
        model.position.x, model.position.y, model.velocity.x, lead.present, lead.dRel, lead.vLead,
        sm['carState'].leftBlinker or sm['carState'].rightBlinker, sm['carState'].rightBlinker)

    if self.camry_stop_brake is not None:
      if reset_state:
        self.camry_stop_brake.reset()
      else:
        model = sm['modelV2']
        lead = sm['radarState'].leadOne
        output_a_target_e2e, output_should_stop_e2e = self.camry_stop_brake.update(
          v_ego, model.action.desiredAcceleration, output_a_target_e2e, output_should_stop_e2e,
          model.position.x, model.velocity.x, lead.present, lead.dRel, sm['carState'].gasPressed, lead.vLead)

    if self.lead_follow_priority is not None:
      if reset_state:
        self.lead_follow_priority.reset()
      lead = sm['radarState'].leadOne
      lead_limiting = lead_is_close(lead.present, lead.dRel, lead.vLead, v_ego)
      output_a_target_e2e, output_should_stop_e2e = self.lead_follow_priority.update(
        lead_limiting, output_a_target_mpc, output_a_target_e2e, output_should_stop_e2e)

    if self.go_on_green is not None:
      if reset_state:
        self.go_on_green.reset()
      model = sm['modelV2']
      plan_dist = model.position.x[-1] if len(model.position.x) else 0.0
      lead = sm['radarState'].leadOne
      cs = sm['carState']
      resume = any(be.pressed and be.type in (ButtonType.resumeCruise, ButtonType.accelCruise) for be in cs.buttonEvents)
      output_a_target_e2e, output_should_stop_e2e = self.go_on_green.update(
        v_ego, plan_dist, model.action.shouldStop, model.action.desiredAcceleration, lead.present, lead.dRel,
        cs.brakePressed, output_a_target_e2e, output_should_stop_e2e, cs.gasPressed, resume)

    if self.creep_follow is not None:
      if reset_state:
        self.creep_follow.reset()
      lead = sm['radarState'].leadOne
      creep = self.creep_follow.update(v_ego, lead.present, lead.radar, lead.dRel, lead.vLead, sm['carState'].brakePressed,
                                       output_a_target_e2e, output_should_stop_e2e)
      if creep is not None:  # moving up behind the car ahead at walking pace, to the gap we stopped at
        output_a_target_mpc, output_should_stop_mpc = creep
        output_a_target_e2e, output_should_stop_e2e = creep

    candidates = [(output_a_target_mpc, self.mpc.source, output_should_stop_mpc),
                  (self.a_cruise, LongitudinalPlanSource.cruise, cruise_should_stop),
                  (output_a_target_e2e, LongitudinalPlanSource.e2e, output_should_stop_e2e)]

    output_a_target, self.mpc.source, _ = min(candidates, key=lambda c: c[0])
    stop_now = any(should_stop for _, _, should_stop in candidates)
    if self.lead_go_hold is not None:
      if reset_state:
        self.lead_go_hold.reset()
      lead = sm['radarState'].leadOne
      cs = sm['carState']
      resume = any(be.pressed and be.type in (ButtonType.resumeCruise, ButtonType.accelCruise) for be in cs.buttonEvents)
      if self.lead_go_hold.update(v_ego, lead.present, lead.dRel, lead.vLead, cs.gasPressed or resume):
        output_a_target, stop_now = min(output_a_target, 0.0), True
    self.output_should_stop = stop_now  # once per frame: StopHold counts every assignment
    if self.lane_change_accel is not None:
      output_a_target, self.mpc.source = self.lane_change_accel.update(
        sm, v_ego, reset_state, prev_accel_constraint, self.mpc, self.v_desired_filter.x, a_prev, output_a_target,
        self.mpc.source, self.a_cruise, output_a_target_e2e, self.output_should_stop, self.fcw,
        lambda mpc: get_accel_from_plan(np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, mpc.v_solution),
                                        np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, mpc.a_solution),
                                        CONTROL_N_T_IDX, action_t=action_t))
    if self.camry_ease_off is not None:
      if reset_state:
        self.camry_ease_off.reset()
      else:
        lead = sm['radarState'].leadOne
        t_follow = RELAXED_T_FOLLOW if personality == log.LongitudinalPersonality.relaxed else get_T_FOLLOW(personality)
        output_a_target = self.camry_ease_off.update(v_ego, output_a_target, prev_output_a_target, lead.present, lead.radar, lead.dRel,
                                                     lead.vLead, lead.aLeadK, t_follow, sm['carState'].gasPressed)
    if self.camry_lead_brake is not None:
      if reset_state:
        self.camry_lead_brake.reset()
      else:
        lead = sm['radarState'].leadOne
        output_a_target = self.camry_lead_brake.update(v_ego, output_a_target, lead.present, lead.radar, lead.dRel,
                                                       lead.vLead, lead.aLeadK, sm['carState'].gasPressed)
    if self.camry_cut_in is not None:
      if reset_state:
        self.camry_cut_in.reset()
      else:
        output_a_target = self.camry_cut_in.update(v_ego, output_a_target, *self.cut_in_inputs(sm))
    if self.camry_drive_mode is not None:
      if reset_state:
        self.camry_drive_mode.reset()
      output_a_target = self.camry_drive_mode.limit(drive_mode, v_ego, output_a_target, a_prev)
    self.output_a_target = np.clip(output_a_target, ACCEL_MIN, ACCEL_MAX)
    self.output_a_target = self.limit_no_lead_decel(sm, self.output_a_target, v_ego, v_cruise, self.output_should_stop, self.fcw)

    self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.output_a_target + a_prev) / 2.0

  @staticmethod
  def cut_in_inputs(sm):
    model, cs, lead = sm['modelV2'], sm['carState'], sm['radarState'].leadOne
    age = (sm.logMonoTime['modelV2'] - sm.logMonoTime['radarTracks']) * 1e-9
    cars = []
    if age < CUT_IN_RADAR_MAX_AGE:  # a stopped radar stream must not leave old cars behind
      cars = [(pt.trackId, pt.dRel, pt.yRel, pt.vRel) for pt in sm['radarTracks'].points if pt.trackId >= CUT_IN_TRACK_ID_BASE]
    center = None
    if len(model.laneLines) >= 3:
      left, right = model.laneLines[1], model.laneLines[2]
      center = lane_center(left.x, left.y, right.y, model.laneLineProbs, model.position.x, model.position.y)
    own_lane_change = cs.leftBlinker or cs.rightBlinker or model.meta.laneChangeState != log.LaneChangeState.off
    return cars, center, lead.present, lead.dRel, own_lane_change, cs.gasPressed

  def publish(self, sm, pm):
    plan_send = messaging.new_message('longitudinalPlan')

    plan_send.valid = sm.all_checks()

    longitudinalPlan = plan_send.longitudinalPlan
    longitudinalPlan.modelMonoTime = sm.logMonoTime['modelV2']
    longitudinalPlan.processingDelay = (plan_send.logMonoTime - sm.logMonoTime['modelV2']) / 1e9
    longitudinalPlan.solverExecutionTime = self.mpc.solve_time

    longitudinalPlan.speeds = self.v_desired_trajectory.tolist()
    longitudinalPlan.accels = self.a_desired_trajectory.tolist()
    longitudinalPlan.jerks = self.j_desired_trajectory.tolist()

    longitudinalPlan.hasLead = sm['radarState'].leadOne.present or sm['radarState'].leadTwo.present
    longitudinalPlan.longitudinalPlanSource = self.mpc.source
    longitudinalPlan.fcw = self.fcw

    longitudinalPlan.aTarget = float(self.output_a_target)
    longitudinalPlan.shouldStop = bool(self.output_should_stop)
    longitudinalPlan.allowBrake = True

    pm.send('longitudinalPlan', plan_send)

    self.publish_longitudinal_plan_sp(sm, pm)
