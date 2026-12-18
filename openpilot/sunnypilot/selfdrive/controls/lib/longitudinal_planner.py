"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

import numpy as np

from openpilot.cereal import messaging, custom
from opendbc.car import structs
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.sunnypilot.selfdrive.controls.lib.e2e_alerts_helper import E2EAlertsHelper
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.smart_cruise_control import SmartCruiseControl
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_assist import SpeedLimitAssist
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_resolver import SpeedLimitResolver
from openpilot.sunnypilot.selfdrive.controls.lib.stop_hold import StopHold
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP
from openpilot.sunnypilot.models.helpers import get_active_bundle
from openpilot.sunnypilot.selfdrive.car.cruise_button_control.controller import CruiseButtonController
from openpilot.sunnypilot.selfdrive.car.cruise_button_control.mpc import MS_TO_MPH, MpcConfig
from openpilot.sunnypilot.selfdrive.car.cruise_button_control.plant import PlantParams

LongitudinalPlanSource = custom.LongitudinalPlanSP.LongitudinalPlanSource
SendButtonState = custom.IntelligentCruiseButtonManagement.SendButtonState
EventNameSP = custom.OnroadEventSP.EventName

# The cruise buttons cannot brake -- the only deceleration available is coasting.
# Warn when the plan needs more than that, rather than quietly closing on a lead.
# The margin keeps borderline cases quiet, and the plan must stay unachievable for
# DECEL_WARN_FRAMES (20Hz) so a momentary dip in the trajectory does not chime.
DECEL_AUTHORITY_MARGIN = 0.15   # m/s^2
DECEL_WARN_FRAMES = 10          # 0.5s at the 20Hz model rate
DECEL_WARN_MIN_SPEED = 5.0      # m/s, no point warning at a crawl
# Only the near-term plan matters. Taking the minimum over the full 2.5s made a
# single dip at the far end raise the alert while the car was tracking fine and
# the planner was not even asking to slow -- which is what made the warning look
# unrelated to what the car was doing.
DECEL_WARN_HORIZON = 1.5        # s
# A lead alone is not enough: sitting behind a car at a steady gap, the plan can
# still ask for more braking than coasting gives (the gap is a little short of
# the desired follow distance, or the set speed was just lowered), and the alert
# fired while nothing was actually getting worse. Only warn while the gap is
# shrinking. The deadband keeps lead-speed noise around zero from counting --
# vRel from the vision lead wanders by a few tenths of a m/s at a steady gap.
LEAD_CLOSING_MIN_SPEED = 0.5    # m/s (~1.1 mph) of closing speed
# Without a closing lead the alert is still possible, but only for a curve the
# car is coming into far too fast: the curve slowdown target (vision or map) has
# to demand far more than coasting gives, for longer. Set-speed and speed-limit
# drops are left out on purpose. They land as a step in the target, so they look
# like a huge braking demand, but reaching the new speed gradually costs nothing.
DECEL_AUTHORITY_MARGIN_NO_LEAD = 1.5   # m/s^2 beyond coast authority
DECEL_WARN_FRAMES_NO_LEAD = 20         # 1.0s at the 20Hz model rate
# Full planner mode, no lead: the e2e request is a smooth acceleration, not a
# stepped target, so it needs less margin than the curve target. The model asks
# for ~-0.7 m/s^2 at an ordinary junction; at this margin that stays quiet and a
# real stop request (-1.2 m/s^2 and beyond, sustained for 1s) chimes.
DECEL_AUTHORITY_MARGIN_E2E = 0.8       # m/s^2 beyond coast authority


def lead_is_closing(lead) -> bool:
  """True when there is a lead and the distance to it is decreasing."""
  return bool(lead.present) and float(lead.vRel) < -LEAD_CLOSING_MIN_SPEED

# Speedometer bias tracking. Slow first-order filter: this is a calibration
# constant, not a signal, so it should settle rather than follow noise.
CLUSTER_RATIO_MIN_SPEED = 5.0   # m/s, ratio is meaningless at a crawl
CLUSTER_RATIO_TAU = 0.002       # per 20Hz tick -> ~25s settling

# Anticipatory coasting from the end-to-end model.
#
# modelV2.action.desiredAcceleration is published every frame regardless of
# experimental mode -- the ACC planner only ignores it because is_e2e is false
# without openpilot longitudinal. The model is trained on human driving, so it
# lifts off for things the ACC MPC cannot see at all: roundabouts, junctions,
# lights. Measured over 26 curvature events on this car it asked to slow before
# the event in 21 of them, with a median lead of 9.9s.
#
# It routinely asks for far more than coasting can deliver (median -0.72 m/s^2
# against -0.19 available, 3.4x), so its request is clamped to what the plant can
# actually do and bounded in how far below the ACC target it may pull. Without
# that bound a red light would drag the setpoint to its floor, the car would
# crawl, and every junction would raise the decel alert.
E2E_COAST_MAX_DROP = 5.0 * CV.MPH_TO_MS   # most the model may pull below the ACC target
E2E_COAST_MIN_SPEED = 8.0                 # m/s, below this the buttons are near their floor
# The mode can be flipped mid-drive (hold CANCEL with cruise off), so the param
# is re-read rather than latched at startup. Once a second is plenty for a
# switch made by hand, and keeps the file read off most planner ticks.
E2E_PARAM_REFRESH_FRAMES = int(1.0 / DT_MDL)

# Full planner mode (CruiseButtonFullPlanner): the buttons stand in for gas and
# brake, so they follow what openpilot longitudinal would command -- the MPC with
# the model's leads, plus the e2e candidate, which upstream builds from the model's
# requested acceleration, the curve slowdown offset and the personality boost.
# There is no bound on how far below the ACC target it may pull: a request to
# stop walks the setpoint down to its floor, and the decel alert is the cue to
# brake. The request is still clamped to what coasting can do, because a target
# the plant cannot reach only drives the setpoint further down than the car will
# actually be, and then it has to climb back up once the request ends.


class NoCurveSpeed:
  def reset(self):
    pass

  def update(self, model, roll) -> float:
    return 0.0


class LongitudinalPlannerSP:
  dt: float

  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP, mpc):
    self.events_sp = EventsSP()
    self.resolver = SpeedLimitResolver()
    self.scc = SmartCruiseControl()
    self.resolver = SpeedLimitResolver()
    self.sla = SpeedLimitAssist(CP, CP_SP)
    self.generation = int(model_bundle.generation) if (model_bundle := get_active_bundle()) else None
    self.source = LongitudinalPlanSource.cruise
    self.e2e_alerts_helper = E2EAlertsHelper()
    self.openpilot_longitudinal = CP.openpilotLongitudinalControl

    self.output_v_target = 0.
    self.output_a_target = 0.
    self.stop_hold = StopHold()

    # Cruise button planner. It lives here rather than in selfdrived because the
    # solve costs ~32ms on device and selfdrived runs at 100Hz -- running it there
    # blew the 10ms budget and raised "system lagging" alerts on the road. plannerd
    # ticks at the 20Hz model rate, and the speed trajectory it plans against is
    # produced right here.
    self.cruise_button_mpc = None
    if Params().get_bool("CruiseButtonMpc"):
      self.cruise_button_mpc = CruiseButtonController(PlantParams(), MpcConfig())
    self.cruise_button = SendButtonState.none
    self._cb_t = 0.0
    self._decel_short_frames = 0
    self._params = Params()
    self.cruise_button_full_planner = self.cruise_button_mpc is not None and self._params.get_bool("CruiseButtonFullPlanner")
    self.output_a_target_e2e = 0.0
    self.e2e_coast_enabled = self._params.get_bool("CruiseButtonE2eCoast")
    self._e2e_param_frame = 0
    self.e2e_coast_active = False

  # LongitudinalPlanner assigns this every frame: a release shorter than the debounce keeps the stop
  @property
  def output_should_stop(self) -> bool:
    return self.stop_hold.should_stop

  @output_should_stop.setter
  def output_should_stop(self, should_stop: bool) -> None:
    self.stop_hold.update(should_stop)

  def update_targets(self, sm: messaging.SubMaster, v_ego: float, a_ego: float, v_cruise: float) -> tuple[float, float]:
    CS = sm['carState']
    v_cruise_cluster_kph = min(CS.vCruiseCluster, V_CRUISE_MAX)
    v_cruise_cluster = v_cruise_cluster_kph * CV.KPH_TO_MS

    long_enabled = sm['carControl'].enabled
    long_override = sm['carControl'].cruiseControl.override

    # Smart Cruise Control
    self.scc.update(sm, long_enabled, long_override, v_ego, a_ego, v_cruise)

    # Speed Limit Resolver
    self.resolver.update(v_ego, sm)

    # Speed Limit Assist
    has_speed_limit = self.resolver.speed_limit_valid or self.resolver.speed_limit_last_valid
    self.sla.update(long_enabled, long_override, v_ego, a_ego, v_cruise_cluster, self.resolver.speed_limit,
                    self.resolver.speed_limit_final_last, has_speed_limit, self.resolver.distance, self.events_sp)

    targets = {
      LongitudinalPlanSource.cruise: (v_cruise, a_ego),
      LongitudinalPlanSource.sccVision: (self.scc.vision.output_v_target, self.scc.vision.output_a_target),
      LongitudinalPlanSource.sccMap: (self.scc.map.output_v_target, self.scc.map.output_a_target),
      LongitudinalPlanSource.speedLimitAssist: (self.sla.output_v_target, self.sla.output_a_target),
    }

    self.source = min(targets, key=lambda k: targets[k][0])
    self.output_v_target, self.output_a_target = targets[self.source]
    return self.output_v_target, self.output_a_target

  def _update_curve_speed(self) -> None:
    # with Smart Cruise Control vision on, curve slowdown is its job, not upstream's e2e curve offset
    scc_curves = self.scc.vision.enabled and (self.openpilot_longitudinal or self.cruise_button_full_planner)
    if scc_curves != isinstance(self.curve_speed, NoCurveSpeed):
      self.curve_speed = NoCurveSpeed() if scc_curves else CurveSpeed(self.dt)

  def update_cruise_button(self, sm: messaging.SubMaster) -> None:
    """Plan the next cruise button press against the unrounded speed trajectory."""
    if self.cruise_button_mpc is None:
      return

    cfg = self.cruise_button_mpc.cfg
    cs = sm['carState']
    cc = sm['carControl']

    # v_desired_trajectory lives on the parent LongitudinalPlanner (this class is
    # its base). It is one cycle old here because the MPC solves it after this runs
    # -- 50ms of staleness against a 0.8s plant deadtime, which is immaterial.
    speeds = getattr(self, 'v_desired_trajectory', None)
    if speeds is None or len(speeds) < 2:
      self.cruise_button = SendButtonState.none
      return

    # The trajectory is non-uniform and spans 2.5s; resample onto the planner grid
    # and hold the final speed past the end of the plan rather than extrapolating.
    plan_t = np.array(ModelConstants.T_IDXS[:len(speeds)], dtype=np.float64)
    grid = np.arange(cfg.n_steps) * cfg.dt
    v_des = np.interp(grid, plan_t, np.asarray(speeds, dtype=np.float64))

    # v_desired_trajectory is NOT bounded by the set speed. Upstream moved the
    # cruise limit out of the MPC (commaai/openpilot#38367): the trajectory is now
    # the lead-following solution alone, and the set speed is enforced separately
    # as an acceleration limit via get_cruise_accel(). Chasing the raw trajectory
    # therefore drives the setpoint straight past the set speed -- measured at
    # +6.8mph mean and +14mph peak over a drive, which is what made the car creep
    # up and then demand more braking than coasting could give.
    v_cruise_kph = min(float(cs.vCruise), V_CRUISE_MAX)
    if v_cruise_kph < V_CRUISE_UNSET:
      v_des = np.minimum(v_des, v_cruise_kph * CV.KPH_TO_MS)

    # Fold in the sunnypilot target (curve slowdown, map, speed limit assist).
    # update_targets() already reduces these to a single minimum, but it was only
    # reaching the ACC accel command -- which does nothing on a car where openpilot
    # has no throttle. Routing it here is what makes those features reach the
    # buttons at all.
    sp_target = float(getattr(self, 'output_v_target', 0.0) or 0.0)
    if sp_target > 1.0:
      v_des = np.minimum(v_des, sp_target)

    # The e2e model's request. In full planner mode it is upstream's whole e2e
    # candidate with no bound below the ACC target; otherwise the anticipatory
    # coast, bounded relative to the ACC target. Both are clamped to coast authority.
    v_demand = None
    if getattr(self, 'cruise_button_full_planner', False):
      v_des, v_demand = self.apply_full_planner_e2e(v_des, float(cs.vEgo), cfg)
    else:
      v_des = self.apply_e2e_coast(sm, v_des, float(cs.vEgo), cfg)

    # Track the speedometer bias live. The setpoint is in cluster units and the car
    # regulates it against its own speedometer (measured: it holds to within
    # -0.10mph of vEgoCluster), so this ratio is the whole of the apparent offset
    # against vEgo. Measuring it rather than fitting a constant keeps it correct
    # across the speed range and self-calibrates if tyre size changes.
    v_cluster = float(cs.vEgoCluster)
    if cs.vEgo > CLUSTER_RATIO_MIN_SPEED and v_cluster > CLUSTER_RATIO_MIN_SPEED:
      ratio = float(np.clip(v_cluster / float(cs.vEgo), 1.0, 1.10))
      p = self.cruise_button_mpc.p
      p.cluster_ratio += CLUSTER_RATIO_TAU * (ratio - p.cluster_ratio)

    # Real elapsed time, not the planner's internal dt. plannerd ticks at the model
    # rate (DT_MDL, 20Hz) while cfg.dt is the MPC's own 0.1s grid, so advancing by
    # cfg.dt ran this clock at 2x real time and halved every press interval the
    # controller thought it was enforcing.
    self._cb_t += DT_MDL
    ready = bool(cc.enabled and not cc.cruiseControl.override and
                 not cc.cruiseControl.cancel and not cc.cruiseControl.resume)
    driver_pressing = any(b.pressed for b in cs.buttonEvents)

    st = self.cruise_button_mpc.update(self._cb_t, float(cs.vEgo), float(cs.aEgo),
                                       float(cs.cruiseState.speedCluster * MS_TO_MPH),
                                       v_des, ready=ready, driver_pressing=driver_pressing)
    if st.action > 0:
      self.cruise_button = SendButtonState.increase
    elif st.action < 0:
      self.cruise_button = SendButtonState.decrease
    else:
      self.cruise_button = SendButtonState.none

    # After the decision, so the alert reflects what was just commanded. v_des is
    # the clamped target the buttons are actually chasing -- not the raw ACC accel
    # trajectory, which upstream no longer bounds by the set speed.
    # Only closing on a lead makes falling short consequential -- see
    # update_decel_authority.
    try:
      lead_closing = lead_is_closing(sm['radarState'].leadOne)
    except Exception:
      lead_closing = False
    self.update_decel_authority(ready, float(cs.vEgo), float(cs.aEgo), st.action,
                                v_des, cfg, lead_closing, self.curve_target(), v_demand)

  def curve_target(self) -> float | None:
    """The lowest active curve slowdown target (vision or map), or None."""
    scc = getattr(self, 'scc', None)
    if scc is None:
      return None
    v = min(float(scc.vision.output_v_target), float(scc.map.output_v_target))
    return v if v < V_CRUISE_UNSET else None

  def apply_e2e_coast(self, sm: messaging.SubMaster, v_des: np.ndarray, v_ego: float, cfg) -> np.ndarray:
    """
    Let the end-to-end model pull the speed target down, within what coasting can
    actually deliver.

    The model sees things the ACC planner cannot -- it asks to slow for junctions
    and roundabouts with no lead car involved. Its raw request is far beyond coast
    authority, so integrate the *clamped* request instead: the result is a target
    the buttons can actually track, which starts falling as soon as the model sees
    the event rather than when the geometry finally bends.
    """
    if not getattr(self, 'e2e_coast_enabled', False) or v_ego < E2E_COAST_MIN_SPEED:
      self.e2e_coast_active = False
      return v_des

    a_req = float(sm['modelV2'].action.desiredAcceleration)
    if not np.isfinite(a_req) or a_req >= 0.0:
      self.e2e_coast_active = False
      return v_des

    # Only what the plant can do. Asking for the model's raw -1.2 m/s^2 would build
    # a target the car can never reach, which is how the setpoint ends up parked at
    # its floor while the decel alert sounds continuously.
    a_coast = max(a_req, float(self.cruise_button_mpc.p.a_min_at(v_ego)))

    t = np.arange(cfg.n_steps) * cfg.dt
    v_e2e = v_ego + a_coast * t

    # Never pull more than E2E_COAST_MAX_DROP below what ACC already wants, so a
    # request to stop degrades into an early lift rather than a crawl.
    v_e2e = np.maximum(v_e2e, v_des - E2E_COAST_MAX_DROP)

    out = np.minimum(v_des, v_e2e)
    self.e2e_coast_active = bool(out[-1] < v_des[-1] - 0.05)
    return out

  def apply_full_planner_e2e(self, v_des: np.ndarray, v_ego: float, cfg) -> tuple[np.ndarray, np.ndarray | None]:
    """
    Fold upstream's e2e longitudinal candidate into the button target, as
    openpilot longitudinal would: the slower of the e2e request and the rest of
    the plan wins.

    Returns the clamped target the buttons chase, and the unclamped speed the
    request implies (for the decel alert), or None when e2e is off.
    """
    a_req = float(getattr(self, 'output_a_target_e2e', 0.0))
    if not getattr(self, 'e2e_coast_enabled', False) or not np.isfinite(a_req):
      self.e2e_coast_active = False
      return v_des, None

    p = self.cruise_button_mpc.p
    a_plant = float(np.clip(a_req, p.a_min_at(v_ego), p.a_max_at(v_ego)))

    t = np.arange(cfg.n_steps) * cfg.dt
    v_e2e = np.maximum(v_ego + a_plant * t, 0.0)
    v_demand = np.maximum(v_ego + a_req * t, 0.0)

    out = np.minimum(v_des, v_e2e)
    self.e2e_coast_active = bool(out[-1] < v_des[-1] - 0.05)
    return out, v_demand

  def update_decel_authority(self, ready: bool, v_ego: float, a_ego: float, action: int,
                             v_des: np.ndarray, cfg, lead_closing: bool,
                             v_curve: float | None = None, v_demand: np.ndarray | None = None) -> None:
    """
    Warn when the buttons cannot slow the car as fast as the target they are
    chasing demands.

    This reads the *clamped* target (v_des), not a_desired_trajectory. The raw ACC
    acceleration trajectory is no longer bounded by the set speed upstream
    (commaai/openpilot#38367), so it routinely contains deceleration that the car
    is under no obligation to produce: on one drive it exceeded coast authority in
    16.5% of engaged frames and raised this alert while the car was holding a
    steady 40mph with the setpoint dithering normally.

    Two cases:
      * closing on a lead: checked against the full target with a small margin,
        since falling short means the gap keeps shrinking.
      * otherwise: checked only against the curve slowdown target (v_curve) and,
        in full planner mode, the unclamped e2e request (v_demand), with a much
        larger margin and a longer persistence. A steady or opening gap, a
        lowered set speed, or a speed limit drop never raises it.

    In both cases it requires all of:
      * the target demands more deceleration than coasting can provide,
      * the planner is not asking to go faster (so it is already doing its best),
      * the car is measurably not decelerating that hard.
    """
    # Without a closing lead, falling short of the full target costs nothing:
    # lowering the set speed or holding a steady gap only means arriving at the
    # new speed gradually. A curve taken too fast is the exception, so only the
    # curve target is checked, and only for a gross shortfall. In full planner
    # mode the e2e request is checked too: it is the planner asking to brake.
    checks = []
    if lead_closing:
      checks.append((v_des, DECEL_AUTHORITY_MARGIN))
      frames = DECEL_WARN_FRAMES
    else:
      if v_curve is not None and v_des is not None:
        checks.append((np.full(len(v_des), v_curve), DECEL_AUTHORITY_MARGIN_NO_LEAD))
      if v_demand is not None:
        checks.append((v_demand, DECEL_AUTHORITY_MARGIN_E2E))
      frames = DECEL_WARN_FRAMES_NO_LEAD

    if not checks or not ready or v_ego < DECEL_WARN_MIN_SPEED:
      self._decel_short_frames = 0
      return

    available = float(self.cruise_button_mpc.p.a_min_at(v_ego))
    doing_our_best = action <= 0

    def short_of(target, margin) -> bool:
      if target is None or len(target) < 2:
        return False
      # Deceleration implied by the target over the near horizon.
      n = min(max(2, int(round(DECEL_WARN_HORIZON / cfg.dt))), len(target))
      required = (float(target[n - 1]) - v_ego) / (n * cfg.dt)
      beyond_authority = required < available - margin
      falling_short = a_ego > required + DECEL_AUTHORITY_MARGIN
      return beyond_authority and falling_short

    if doing_our_best and any(short_of(t, m) for t, m in checks):
      self._decel_short_frames += 1
    else:
      self._decel_short_frames = 0

    if self._decel_short_frames >= frames:
      self.events_sp.add(EventNameSP.insufficientDecelAuthority)

  def refresh_e2e_param(self) -> None:
    self._e2e_param_frame = (getattr(self, '_e2e_param_frame', 0) + 1) % E2E_PARAM_REFRESH_FRAMES
    if self._e2e_param_frame == 0:
      self.e2e_coast_enabled = self._params.get_bool("CruiseButtonE2eCoast")

  def update(self, sm: messaging.SubMaster) -> None:
    self._update_curve_speed()

    self.events_sp.clear()
    self.e2e_alerts_helper.update(sm, self.events_sp)
    self.refresh_e2e_param()
    self.update_cruise_button(sm)

  def publish_longitudinal_plan_sp(self, sm: messaging.SubMaster, pm: messaging.PubMaster) -> None:
    plan_sp_send = messaging.new_message('longitudinalPlanSP')

    plan_sp_send.valid = sm.all_checks(service_list=['carState', 'controlsState'])

    longitudinalPlanSP = plan_sp_send.longitudinalPlanSP
    longitudinalPlanSP.longitudinalPlanSource = self.source
    longitudinalPlanSP.vTarget = float(self.output_v_target)
    longitudinalPlanSP.aTarget = float(self.output_a_target)
    longitudinalPlanSP.events = self.events_sp.to_msg()
    longitudinalPlanSP.cruiseButton = self.cruise_button

    # Smart Cruise Control
    smartCruiseControl = longitudinalPlanSP.smartCruiseControl
    # Vision Control
    sccVision = smartCruiseControl.vision
    sccVision.state = self.scc.vision.state
    sccVision.vTarget = float(self.scc.vision.output_v_target)
    sccVision.aTarget = float(self.scc.vision.output_a_target)
    sccVision.currentLateralAccel = float(self.scc.vision.current_lat_acc)
    sccVision.maxPredictedLateralAccel = float(self.scc.vision.max_pred_lat_acc)
    sccVision.enabled = self.scc.vision.is_enabled
    sccVision.active = self.scc.vision.is_active
    # Map Control
    sccMap = smartCruiseControl.map
    sccMap.state = self.scc.map.state
    sccMap.vTarget = float(self.scc.map.output_v_target)
    sccMap.aTarget = float(self.scc.map.output_a_target)
    sccMap.enabled = self.scc.map.is_enabled
    sccMap.active = self.scc.map.is_active

    # Speed Limit
    speedLimit = longitudinalPlanSP.speedLimit
    resolver = speedLimit.resolver
    resolver.speedLimit = float(self.resolver.speed_limit)
    resolver.speedLimitLast = float(self.resolver.speed_limit_last)
    resolver.speedLimitFinal = float(self.resolver.speed_limit_final)
    resolver.speedLimitFinalLast = float(self.resolver.speed_limit_final_last)
    resolver.speedLimitValid = self.resolver.speed_limit_valid
    resolver.speedLimitLastValid = self.resolver.speed_limit_last_valid
    resolver.speedLimitOffset = float(self.resolver.speed_limit_offset)
    resolver.distToSpeedLimit = float(self.resolver.distance)
    resolver.source = self.resolver.source
    assist = speedLimit.assist
    assist.state = self.sla.state
    assist.enabled = self.sla.is_enabled
    assist.active = self.sla.is_active
    assist.vTarget = float(self.sla.output_v_target)
    assist.aTarget = float(self.sla.output_a_target)

    # E2E Alerts
    e2eAlerts = longitudinalPlanSP.e2eAlerts
    e2eAlerts.greenLightAlert = self.e2e_alerts_helper.green_light_alert
    e2eAlerts.leadDepartAlert = self.e2e_alerts_helper.lead_depart_alert

    pm.send('longitudinalPlanSP', plan_sp_send)
