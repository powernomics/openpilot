import math

from opendbc.car.interfaces import ACCEL_MAX
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.drive_helpers import should_stop

MIN_GAP = 1.5  # m, measured from the front bumper
STOP_GAP = MIN_GAP + 0.5  # Reserve for measurement and actuation error.
RESTART_GAP = STOP_GAP + 0.5
MAX_CREEP_SPEED = 10.0 * CV.KPH_TO_MS
QUEUE_STOP_DISTANCE = 6.0  # openpilot's existing MPC standstill target
MAX_CREEP_ACCEL = 0.5  # m/s² behind a nearby lead
MIN_OPENING_SPEED = 0.2  # m/s of measured separation
CREEP_RESPONSE_TIME = 1.0  # s to close the measured speed difference
MAX_LEAD_AGE_NS = round(3 * DT_MDL * 1e9)
RESTART_CONFIRM_NS = round(5 * DT_MDL * 1e9)


class StingerStopAndGo:
  def __init__(self, CP, prefer_scc: bool):
    self.brake_limit = -CP.stopAccel
    self.actuator_delay = CP.longitudinalActuatorDelay + DT_MDL
    self.prefer_scc = prefer_scc
    self.reset()

  def reset(self):
    self.hold = False
    self.hold_requires_radar = False
    self.clear_since_ns = None
    self.last_clear_ns = None
    self.last_queue_lead_ns = None
    self.last_queue_lead_was_scc = False

  def update(self, CS, long_active: bool, lead, lead_time_ns: int, now_ns: int):
    v_ego = CS.vEgo
    if (not long_active or not CS.canValid or CS.gasPressed or CS.brakePressed or CS.regenBraking
        or not math.isfinite(v_ego) or v_ego > MAX_CREEP_SPEED):
      self.reset()
      return None, False

    v_ego = max(0.0, v_ego)
    age_ns = now_ns - lead_time_ns
    lead_valid = (lead is not None and lead.present and math.isfinite(lead.dRel) and lead.dRel > 0.0
                  and lead_time_ns > 0 and 0 <= age_ns <= MAX_LEAD_AGE_NS)
    recent_queue_lead = (self.last_queue_lead_ns is not None and
                         0 <= now_ns - self.last_queue_lead_ns <= MAX_LEAD_AGE_NS + RESTART_CONFIRM_NS)
    if lead_valid and recent_queue_lead and self.last_queue_lead_was_scc and not lead.radar:
      lead_valid = False
    opening_speed = max(0.0, lead.vRel) if lead_valid and math.isfinite(lead.vRel) else 0.0
    if lead_valid and lead.dRel <= QUEUE_STOP_DISTANCE:
      self.last_queue_lead_ns = lead_time_ns
      self.last_queue_lead_was_scc = self.prefer_scc and lead.radar

    # A missing or changing lead cannot clear a confirmed close stop.
    if lead_valid and lead.dRel <= RESTART_GAP:
      self.hold = True
      self.hold_requires_radar |= self.prefer_scc and lead.radar
    if self.hold:
      clear = (lead_valid and lead.dRel > RESTART_GAP and (lead.radar or not self.hold_requires_radar)
               and (opening_speed >= MIN_OPENING_SPEED or lead.dRel > QUEUE_STOP_DISTANCE))
      if clear:
        if self.last_clear_ns is None or not 0 <= lead_time_ns - self.last_clear_ns <= MAX_LEAD_AGE_NS:
          self.clear_since_ns = lead_time_ns
        self.last_clear_ns = lead_time_ns
        if lead_time_ns - self.clear_since_ns >= RESTART_CONFIRM_NS:
          self.reset()
      else:
        self.clear_since_ns = None
        self.last_clear_ns = None

    nearly_stopped = should_stop(v_ego, 0.0)
    if not lead_valid or (self.hold_requires_radar and not lead.radar):
      if self.hold:
        return 0.0 if nearly_stopped else -self.brake_limit, nearly_stopped
      return (0.0, nearly_stopped) if recent_queue_lead else (None, False)

    stop = nearly_stopped and (self.hold or (lead.dRel <= QUEUE_STOP_DISTANCE and opening_speed < MIN_OPENING_SPEED))

    # Budget travel during the actuation lag, assuming the lead could stop now.
    # Keep the vehicle's existing stop-braking limit and let the usual planner request more if needed.
    delay = self.actuator_delay + age_ns * 1e-9
    accel = min(max(CS.aEgo, 0.0), ACCEL_MAX) if math.isfinite(CS.aEgo) and not CS.standstill else 0.0
    speed_after_delay = v_ego + accel * delay
    travel_during_delay = 0.5 * (v_ego + speed_after_delay) * delay
    remaining = max(lead.dRel - STOP_GAP - travel_during_delay, 0.01)
    required_brake = speed_after_delay ** 2 / (2.0 * remaining)
    if required_brake >= self.brake_limit / 2.0:
      return -min(required_brake, self.brake_limit), stop
    if self.hold or stop:
      return 0.0, stop

    # Match a slow departure, then ease back to the normal acceleration limit as the gap opens.
    creep_accel = min(MAX_CREEP_ACCEL, opening_speed / CREEP_RESPONSE_TIME)
    transition = min(1.0, max(0.0, (lead.dRel - QUEUE_STOP_DISTANCE) / RESTART_GAP))
    limit = creep_accel + transition * (ACCEL_MAX - creep_accel)
    return limit if limit < ACCEL_MAX else None, False
