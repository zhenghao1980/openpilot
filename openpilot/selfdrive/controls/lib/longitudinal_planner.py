#!/usr/bin/env python3
import math
import numpy as np

import openpilot.cereal.messaging as messaging
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, LongitudinalPlanSource
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan, should_stop
from openpilot.selfdrive.controls.lib.scc import SccXController
from openpilot.selfdrive.controls.lib.e2e_decel_shadow import E2EDecelShadow
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.common.swaglog import cloudlog

A_CRUISE_MAX_VALS = [1.6, 1.2, 0.8, 0.6]
A_CRUISE_MAX_BP = [0., 10.0, 25., 40.]
J_CRUISE_VALS = [1.6, 1.2, 0.8, 0.6]
A_CRUISE_MIN = -0.5  # upstream #39060: was -1.2, gentler re-accel after slight slow-downs
A_FORCE_DECEL_MIN = -1.2  # upstream #39574: unresponsive driver, soft disable keeps full braking
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]
ALLOW_THROTTLE_THRESHOLD = 0.4
MIN_ALLOW_THROTTLE_SPEED = 2.5

# Lookup table for turns
_A_TOTAL_MAX_V = [1.7, 3.2]
_A_TOTAL_MAX_BP = [20., 40.]

def get_max_accel(v_ego):
  return np.interp(v_ego, A_CRUISE_MAX_BP, A_CRUISE_MAX_VALS)

def get_coast_accel(pitch):
  return np.sin(pitch) * -5.65 - 0.3  # fitted from data using xx/projects/allow_throttle/compute_coast_accel.py

def get_cruise_accel(e2e, v_cruise, v_ego, v_pred, a_cruise_prev, a_target_prev, angle_steers, CP, dt, accel_coast, allow_throttle, a_min=A_CRUISE_MIN):
  max_accel = ACCEL_MAX if e2e else get_max_accel(v_ego)

  if not e2e:
    a_total_max = np.interp(v_ego, _A_TOTAL_MAX_BP, _A_TOTAL_MAX_V)
    a_y = v_ego ** 2 * angle_steers * CV.DEG_TO_RAD / (CP.steerRatio * CP.wheelbase)
    a_x_allowed = math.sqrt(max(a_total_max ** 2 - a_y ** 2, 0.))
    max_accel = min(max_accel, a_x_allowed)
    if not allow_throttle:
      clipped_accel_coast = max(accel_coast, ACCEL_MIN)
      coast_limit = np.interp(v_ego, [MIN_ALLOW_THROTTLE_SPEED, MIN_ALLOW_THROTTLE_SPEED*2], [max_accel, clipped_accel_coast])
      max_accel = min(max_accel, coast_limit)

  # upstream #39589: chase the predicted ego speed (v_desired_filter.x) instead
  # of raw vEgo, avoiding double-counting the current acceleration
  target_accel = np.clip(v_cruise - v_pred, a_min, max_accel)
  j_cruise = np.interp(v_ego, A_CRUISE_MAX_BP, J_CRUISE_VALS)
  # upstream #39127: reference the smaller of the two previous accels so lowering
  # the set speed doesn't wait for the jerk limit to wind down first
  target_accel = float(np.clip(target_accel, min(a_cruise_prev, a_target_prev) - j_cruise * dt, a_cruise_prev + j_cruise * dt))

  return target_accel


class LongitudinalPlanner:
  def __init__(self, CP, init_v=0.0, init_a=0.0, dt=DT_MDL):
    self.CP = CP
    self.mpc = LongitudinalMpc(dt=dt)
    self.fcw = False
    self.dt = dt
    self.allow_throttle = True
    # upstream #39248/#39440: per-personality accel boost on the e2e target
    self.accel_boost = AccelBoost()
    # upstream #39307: gentle slowdown for upcoming curves
    self.curve_speed = CurveSpeed(self.dt)

    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.a_cruise = init_a
    self.output_a_target = init_a
    self.output_should_stop = False

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)

    self.scc_x = SccXController(CP)
    # Passive shadow logger: records e2e no-lead decel episodes to
    # /data/e2e_decel_shadow.jsonl. Never influences control outputs.
    self.shadow = E2EDecelShadow(self.dt)
    # tsc-d: last SccXOutput, forwarded to publish() for the sccXState message
    self._scc_x_out = None

  def update(self, sm):
    if len(sm['carControl'].orientationNED) == 3:
      accel_coast = get_coast_accel(sm['carControl'].orientationNED[1])
    else:
      accel_coast = ACCEL_MAX

    v_ego = sm['carState'].vEgo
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

    throttle_probs = sm['modelV2'].meta.disengagePredictions.gasPressProbs
    throttle_prob = throttle_probs[1] if len(throttle_probs) > 1 else 1.0
    self.allow_throttle = throttle_prob > ALLOW_THROTTLE_THRESHOLD or v_ego <= MIN_ALLOW_THROTTLE_SPEED

    steer_angle_without_offset = sm['carState'].steeringAngleDeg - sm['vehicleParameters'].angleOffsetDeg

    # SCC-X (fused curve speed control). Inactive/disabled -> outputs stay None
    # and every line below behaves exactly as stock.
    scc_x = self.scc_x.update(sm, v_ego, sm['carState'].aEgo, v_cruise,
                              long_enabled=not long_control_off,
                              long_override=sm['carControl'].cruiseControl.override,
                              personality=sm['selfdriveState'].personality)
    if scc_x.v_cruise_cap is not None:
      v_cruise = min(v_cruise, scc_x.v_cruise_cap)
    # tsc-d: keep the output for the sccXState publish
    self._scc_x_out = scc_x

    if reset_state:
      self.v_desired_filter.x = v_ego
      self.output_a_target = np.clip(sm['carState'].aEgo, ACCEL_MIN, ACCEL_MAX)
      self.a_cruise = self.output_a_target
      self.accel_boost.reset()
      self.curve_speed.reset()

    # Prevent divergence, smooth in current v_ego
    self.v_desired_filter.x = max(0.0, self.v_desired_filter.update(v_ego))

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (reset_state or sm['carState'].standstill)

    self.mpc.set_weights(prev_accel_constraint, personality=sm['selfdriveState'].personality)
    self.mpc.set_cur_state(self.v_desired_filter.x, self.output_a_target)
    if self.CP.openpilotLongitudinalControl:
      self.mpc.update(sm['modelV2'], sm['radarState'], personality=sm['selfdriveState'].personality)
    else:
      self.mpc.update(None, sm['radarState'], personality=sm['selfdriveState'].personality)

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
    # upstream #39307: gentle slowdown for upcoming curves
    curve_offset = self.curve_speed.update(sm['modelV2'], sm['vehicleParameters'].roll)
    output_a_target_e2e = sm['modelV2'].action.desiredAcceleration + curve_offset
    output_should_stop_e2e = sm['modelV2'].action.shouldStop

    self.a_cruise = get_cruise_accel(sm['selfdriveState'].experimentalMode, v_cruise, v_ego, self.v_desired_filter.x,
                                     self.a_cruise, self.output_a_target, steer_angle_without_offset, self.CP, self.dt,
                                     accel_coast, self.allow_throttle, a_min=a_cruise_min)
    cruise_should_stop = should_stop(v_ego, self.a_cruise)

    output_a_target_e2e = self.accel_boost.update(sm, output_a_target_e2e, curve_offset)

    candidates = [(output_a_target_mpc, self.mpc.source, output_should_stop_mpc),
                  (self.a_cruise, LongitudinalPlanSource.cruise, cruise_should_stop)]
    if sm['selfdriveState'].experimentalMode:
      candidates.append((output_a_target_e2e, LongitudinalPlanSource.e2e, output_should_stop_e2e))
    if scc_x.a_target is not None:
      # NOTE: labeled "cruise" because longitudinalPlanSource is a cereal enum;
      # adding an "scc" value would require a cereal schema change. Debug via
      # the SCC-X state in the controller instead.
      candidates.append((scc_x.a_target, LongitudinalPlanSource.cruise, False))

    output_a_target, self.mpc.source, _ = min(candidates, key=lambda c: c[0])
    self.output_should_stop = any(should_stop for _, _, should_stop in candidates)
    self.output_a_target = np.clip(output_a_target, ACCEL_MIN, ACCEL_MAX)

    self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.output_a_target + a_prev) / 2.0

    # Shadow logging (passive; exceptions must never propagate)
    try:
      leads = sm['modelV2'].leadsV3
      m_prob = float(leads[0].prob) if len(leads) else 0.0
      m_dist = float(leads[0].x[0]) if len(leads) and len(leads[0].x) else 0.0
      vx = sm['modelV2'].velocity.x
      self.shadow.update(
        sm.logMonoTime['modelV2'] / 1e9,
        experimental=sm['selfdriveState'].experimentalMode,
        long_active=not long_control_off,
        source_is_e2e=self.mpc.source == LongitudinalPlanSource.e2e,
        radar_lead=sm['radarState'].leadOne.present,
        a_target=float(self.output_a_target),
        v_ego=v_ego,
        gas_pressed=sm['carState'].gasPressed,
        model_should_stop=bool(sm['modelV2'].action.shouldStop),
        model_v10_ms=float(vx[-1]) if len(vx) else 0.0,
        model_lead_prob=m_prob,
        model_lead_dist_m=m_dist,
      )
    except Exception:
      cloudlog.exception("e2e_decel_shadow update failed")

  def publish(self, sm, pm):
    plan_send = messaging.new_message('longitudinalPlan')

    plan_send.valid = sm.all_checks()

    longitudinalPlan = plan_send.longitudinalPlan
    longitudinalPlan.modelMonoTime = sm.logMonoTime['modelV2']
    longitudinalPlan.processingDelay = (plan_send.logMonoTime - sm.logMonoTime['modelV2']) / 1e9  # upstream #39210: fix units (was subtracting ns from s)
    longitudinalPlan.solverExecutionTime = self.mpc.solve_time

    longitudinalPlan.speeds = self.v_desired_trajectory.tolist()
    longitudinalPlan.accels = self.a_desired_trajectory.tolist()
    longitudinalPlan.jerks = self.j_desired_trajectory.tolist()

    longitudinalPlan.hasLead = sm['radarState'].leadOne.present
    longitudinalPlan.longitudinalPlanSource = self.mpc.source
    longitudinalPlan.fcw = self.fcw

    longitudinalPlan.aTarget = float(self.output_a_target)
    longitudinalPlan.shouldStop = bool(self.output_should_stop)
    longitudinalPlan.allowBrake = True
    longitudinalPlan.allowThrottle = bool(self.allow_throttle)

    pm.send('longitudinalPlan', plan_send)

    # sccXState: full SCC-X observability (mapd 功能说明书 3.8) — state, source
    # attribution, per-source confidence and the raw map target for tsc-d tuning
    if self._scc_x_out is not None:
      scc_msg = messaging.new_message('sccXState')
      scc_msg.valid = sm.all_checks()
      s = scc_msg.sccXState
      o = self._scc_x_out
      s.enabled = self.scc_x.enabled
      s.mapEnabled = self.scc_x.map_enabled
      s.state = o.state
      s.source = o.source
      s.active = o.active
      s.vCruiseCap = o.v_cruise_cap if o.v_cruise_cap is not None else -1.
      s.aTarget = o.a_target if o.a_target is not None else 0.
      s.debugVTarget = o.debug_v_target
      s.vMap = self.scc_x.map_est.v_target
      s.confMap = self.scc_x.map_est.confidence
      s.confVisionA = self.scc_x.vision_a.confidence
      s.confVisionB = self.scc_x.vision_b.confidence
      s.vArb = self.scc_x._v_arb
      s.mapReachDistance = self.scc_x.map_est.reach_distance
      pm.send('sccXState', scc_msg)
