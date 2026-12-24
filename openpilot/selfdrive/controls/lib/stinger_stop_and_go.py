import math
from typing import NamedTuple

from opendbc.car.interfaces import ACCEL_MAX
from opendbc.car.structs import CarState
from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.car.scc_following import scc_following_time
from openpilot.selfdrive.controls.lib.drive_helpers import should_stop

MIN_GAP = 1.5  # m, measured from the front bumper
STOP_GAP = MIN_GAP + 0.5  # Reserve for measurement and actuation error.
GAP_CORRECTION_START = STOP_GAP + 0.2  # Allow for the SCC distance steps before reapproaching.
RESTART_GAP = STOP_GAP + 0.5
SCC_DEPARTURE_GAP = STOP_GAP + 0.25  # Leave clearance for the first creep command.
MAX_CREEP_SPEED = 10.0 * CV.KPH_TO_MS
QUEUE_LEAD_DISTANCE = 6.0
QUEUE_FULL_SPEED = 5.0 * CV.KPH_TO_MS
QUEUE_BLEND_END_SPEED = 15.0 * CV.KPH_TO_MS
QUEUE_ACCEL_TRANSITION_DISTANCE = 2.5
BRAKE_BUILDUP_NS = round(5 * DT_MDL * 1e9)
MAX_CREEP_ACCEL = 0.5  # m/s² behind a nearby lead
MAX_APPROACH_SPEED = 0.5  # m/s of extra closing speed
GAP_CORRECTION_SPEED = 0.35  # m/s, when reapproaching a stopped lead
GAP_CORRECTION_TAPER = 2.2  # s of remaining travel to start tapering creep speed
GAP_CORRECTION_BRAKE_RELEASE = 0.8  # m/s³, while easing out of a hold
CRAWL_STOP_SPEED = 0.12  # m/s, just above the wheel-speed standstill threshold
CRAWL_STOP_DECEL = 0.30  # m/s², initial request for a gentle stop
COMFORT_BRAKE_START = 0.30  # m/s² of required braking before starting a gentle approach correction
COMFORT_BRAKE_FULL = 0.45  # m/s² of required braking at which the correction stops blending in
MIN_OPENING_SPEED = 0.2  # m/s of measured separation
MIN_SCC_OPENING_SPEED = 0.09  # The SCC signal is quantized in 0.1 m/s steps.
MIN_LEAD_DEPARTURE = 0.3  # m of measured movement while ego is stopped
SCC_RANGE_TOLERANCE = 0.15  # m between consecutive samples
SCC_REL_SPEED_TOLERANCE = 0.05  # m/s, half a step of the SCC relative speed signal
CREEP_RESPONSE_TIME = 1.0  # s to close the measured speed difference
MAX_LEAD_AGE_NS = round(3 * DT_MDL * 1e9)
RESTART_CONFIRM_NS = round(5 * DT_MDL * 1e9)
SCC_DEPARTURE_CONFIRM_NS = round(3 * DT_MDL * 1e9)
SCC_DEPARTURE_RECHECK_NS = round(DT_MDL * 1e9)
SCC_REACQUIRE_MAX_NS = round(4 * DT_MDL * 1e9)
SCC_STOP_REACQUIRE_MAX_NS = 1_000_000_000
SCC_REACQUIRE_LATERAL_TOLERANCE = 0.25  # m
SCC_REACQUIRE_SPEED_TOLERANCE = 0.6  # m/s
SCC_DEPARTURE_ACCEL_LIMIT = 2.0  # m/s², plausible lead acceleration while SCC is briefly unavailable
SCC_STOP_LEAD_RECOVERY_NS = 600_000_000
MODEL_STOP_CAPTURE_SPEED = 0.5  # m/s, before reporting standstill
MIN_RESTART_MODEL_ACCEL = -0.1  # Ignore only weak model deceleration after a confirmed SCC departure.
MODEL_CLEAR_CONFIRM_NS = 500_000_000
SCC_FORWARD_GEARS = (CarState.GearShifter.drive, CarState.GearShifter.sport, CarState.GearShifter.manumatic)


def scc_queue_blend(v_ego, lead) -> float:
  if (lead is None or not lead.present or not lead.radar or lead.dRel <= 0.0
      or not all(math.isfinite(v) for v in (v_ego, lead.dRel, lead.vLead, lead.vRel, lead.aLeadK, lead.aLeadTau))):
    return 0.0
  speed = max(abs(v_ego), lead.vLead, v_ego + lead.vRel)
  return min(1.0, max(0.0, (QUEUE_BLEND_END_SPEED - speed) / (QUEUE_BLEND_END_SPEED - QUEUE_FULL_SPEED)))


def stinger_radar_is_valid(sm, service='radarState') -> bool:
  data = sm[service]
  errors = data.radarErrors if service == 'radarState' else data.errors
  return sm.all_checks([service]) and not (errors.canError or errors.radarFault or errors.wrongConfig or errors.radarUnavailableTemporary)


def stinger_scc_confirmed_restart(sm, lead, now_ns) -> bool:
  restart_lead_id = sm['controlsState'].stingerSccRestartLeadId
  if restart_lead_id < 0 or restart_lead_id != lead.radarTrackId:
    return False
  controls_time_ns = sm.logMonoTime['controlsState']
  return (lead.dRel >= SCC_DEPARTURE_GAP and lead.vRel >= -SCC_REL_SPEED_TOLERANCE
          and controls_time_ns > 0 and abs(now_ns - controls_time_ns) <= MAX_LEAD_AGE_NS
          and sm.all_checks(['controlsState']))


def stinger_scc_control_lead(sm, v_ego, now_ns):
  # The Stinger controller's radarTracks come from the isolated factory SCC.
  # radarState is published on the model clock and can lag this sample.
  tracks = sm['radarTracks'].points
  lead_time_ns = sm.logMonoTime['radarTracks']
  if (len(tracks) != 1 or not stinger_radar_is_valid(sm, 'radarTracks')
      or lead_time_ns <= 0 or not 0 <= now_ns - lead_time_ns <= MAX_LEAD_AGE_NS):
    return None, lead_time_ns
  point = tracks[0]
  lead = log.RadarState.LeadData.new_message(present=True, radar=True, radarTrackId=point.trackId, dRel=point.dRel,
                                            yRel=point.yRel, vRel=point.vRel, vLead=v_ego + point.vRel)
  return lead, lead_time_ns


class StingerModelStop:
  def __init__(self):
    self.reset()

  def reset(self):
    self.holding = False
    self.stopped_lead_id = None
    self.lead_recovery_until_ns = None
    self.clear_since_ns = None
    self.weak_clear_since_ns = None
    self.last_clear_ns = None

  def recover_stationary_lead(self, track_id, stationary_since_ns, lead_time_ns, now_ns):
    if self.lead_recovery_until_ns is None:
      return
    if now_ns > self.lead_recovery_until_ns:
      self.lead_recovery_until_ns = None
    elif lead_time_ns - stationary_since_ns >= RESTART_CONFIRM_NS:
      # Bind an established queue lead early in this stop. Departure still
      # requires fresh movement evidence and a cleared model stop.
      self.stopped_lead_id = track_id
      self.lead_recovery_until_ns = None

  def update(self, v_ego, now_ns, action, model_time_ns, queue_lead_id, scc_departing, correcting_gap,
             resume_requested, plan_permits_restart, *, scc_opening=False, model_creep_ok=False):
    fresh = (action is not None and model_time_ns > 0 and 0 <= now_ns - model_time_ns <= MAX_LEAD_AGE_NS
             and math.isfinite(action.desiredAcceleration))
    same_stop_lead = queue_lead_id is not None and (not self.holding or self.stopped_lead_id == queue_lead_id)
    stop_requested = fresh and action.shouldStop and not (scc_opening and same_stop_lead and model_creep_ok)
    if (not self.holding and fresh and v_ego <= MODEL_STOP_CAPTURE_SPEED
        and (stop_requested or action.desiredAcceleration < MIN_RESTART_MODEL_ACCEL)):
      self.holding = True
      self.stopped_lead_id = queue_lead_id
      self.lead_recovery_until_ns = now_ns + SCC_STOP_LEAD_RECOVERY_NS if queue_lead_id is None else None
    if not self.holding:
      return False

    # A missing sample keeps the model stop in force. The SCC guard separately
    # checks whether a target reacquired after a brief gap matches the original lead.
    if queue_lead_id is not None and self.stopped_lead_id != queue_lead_id:
      self.stopped_lead_id = None
    same_lead_departing = scc_departing and self.stopped_lead_id is not None
    if not fresh or stop_requested or action.desiredAcceleration < MIN_RESTART_MODEL_ACCEL:
      self.clear_since_ns = self.weak_clear_since_ns = self.last_clear_ns = None
      return True

    if self.last_clear_ns is None or not 0 <= model_time_ns - self.last_clear_ns <= MAX_LEAD_AGE_NS:
      self.clear_since_ns = self.weak_clear_since_ns = None
    self.last_clear_ns = model_time_ns
    if self.weak_clear_since_ns is None:
      self.weak_clear_since_ns = model_time_ns
    clear_accel = 0.0 if same_lead_departing else 0.1
    if action.desiredAcceleration < clear_accel:
      self.clear_since_ns = None
    elif self.clear_since_ns is None:
      self.clear_since_ns = model_time_ns

    # Weak model-clear evidence can accumulate during SCC confirmation. It is
    # usable only once the original SCC lead is confirmed to be opening.
    clear_since_ns = self.weak_clear_since_ns if same_lead_departing and scc_opening else self.clear_since_ns
    model_clear = clear_since_ns is not None and model_time_ns - clear_since_ns >= MODEL_CLEAR_CONFIRM_NS
    same_lead_gap_correction = correcting_gap and self.stopped_lead_id is not None
    if model_clear and plan_permits_restart and (resume_requested or same_lead_departing or same_lead_gap_correction):
      self.reset()
    return self.holding


class StoppedLeadSample(NamedTuple):
  track_id: int
  time_ns: int
  distance: float
  relative_speed: float
  lateral_position: float


def scc_reacquired(previous, lead, lead_time_ns, *, max_age_ns=SCC_REACQUIRE_MAX_NS, speed_tolerance=SCC_REACQUIRE_SPEED_TOLERANCE) -> bool:
  dt_ns = lead_time_ns - previous.time_ns
  predicted_change = (previous.relative_speed + lead.vRel) * 0.5 * dt_ns * 1e-9
  return (0 < dt_ns <= max_age_ns
          and abs(lead.vRel - previous.relative_speed) <= speed_tolerance
          and abs(lead.yRel - previous.lateral_position) <= SCC_REACQUIRE_LATERAL_TOLERANCE
          and abs(lead.dRel - previous.distance - predicted_change) <= SCC_RANGE_TOLERANCE)


def stopping_brake(v_ego, a_ego, delay, distance, stop_gap):
  accel = min(max(a_ego, 0.0), ACCEL_MAX) if math.isfinite(a_ego) else 0.0
  speed_after_delay = v_ego + accel * delay
  travel_during_delay = 0.5 * (v_ego + speed_after_delay) * delay
  remaining = max(distance - stop_gap - travel_during_delay, 0.01)
  return speed_after_delay ** 2 / (2.0 * remaining), travel_during_delay


class StingerStopAndGo:
  def __init__(self, CP, prefer_scc: bool):
    self.brake_limit = -CP.stopAccel
    self.actuator_delay = CP.longitudinalActuatorDelay + DT_MDL
    self.prefer_scc = prefer_scc
    self.model_stop = StingerModelStop()
    self.reset()

  def reset(self):
    self.hold = False
    self.hold_requires_radar = False
    self.hold_lead_id = None
    self.clear_since_ns = None
    self.last_clear_ns = None
    self.last_queue_lead_ns = None
    self.last_queue_lead_was_scc = False
    self.last_queue_lead_was_close = False
    self.last_queue_scc_sample = None
    self.interrupted_scc_sample = None
    self.lost_scc_stop_brake = None
    self.stopped_lead_sample = None
    self.stopped_lead_missing = False
    self.stationary_since_ns = None
    self.departure_open_since_ns = None
    self.last_opening_sample_ns = None
    self.stopped_lead_distance = 0.0
    self.stopped_lead_travel = 0.0
    self.released_lead_id = None
    self.scc_restart_lead_id = -1
    self.correcting_gap = False
    self.correction_last_distance = 0.0
    self.correction_opening_sample = None
    self.correction_interrupted = False
    self.model_stop.reset()

  def _lead_has_moved(self, lead, lead_time_ns, v_ego, stopped_in_forward_gear):
    previous = self.stopped_lead_sample
    if not stopped_in_forward_gear or lead is None or lead.radarTrackId < 0:
      self.stopped_lead_missing = (stopped_in_forward_gear and previous is not None
                                   and previous.track_id == self.model_stop.stopped_lead_id)
      if not self.stopped_lead_missing:
        self.stopped_lead_sample = None
      self.stationary_since_ns = None
      self.departure_open_since_ns = None
      self.last_opening_sample_ns = None
      return False

    dt_ns = lead_time_ns - previous.time_ns if previous is not None else 0
    distance_change = lead.dRel - previous.distance if previous is not None else 0.0
    expected_change = lead.vRel * dt_ns * 1e-9
    if self.stopped_lead_missing and previous is not None and previous.track_id != lead.radarTrackId:
      # The first reading can show a speed step before the range steps up.
      stationary_match = (abs(previous.relative_speed) <= SCC_REL_SPEED_TOLERANCE
                          and abs(lead.vRel) <= MIN_SCC_OPENING_SPEED + SCC_REL_SPEED_TOLERANCE)
      opening_match = lead.vRel >= MIN_SCC_OPENING_SPEED and distance_change >= 0.09
      max_age = SCC_STOP_REACQUIRE_MAX_NS if stationary_match or opening_match else SCC_REACQUIRE_MAX_NS
      # Account for acceleration during a measured opening and one combined
      # SCC speed step of quantization error. Range and lateral checks still apply.
      speed_tolerance = SCC_REACQUIRE_SPEED_TOLERANCE
      if opening_match:
        speed_tolerance = max(speed_tolerance, SCC_DEPARTURE_ACCEL_LIMIT * dt_ns * 1e-9 + 2 * SCC_REL_SPEED_TOLERANCE)
      if (previous.track_id == self.model_stop.stopped_lead_id
          and v_ego <= SCC_REL_SPEED_TOLERANCE and min(previous.relative_speed, lead.vRel) >= -SCC_REL_SPEED_TOLERANCE
          and scc_reacquired(previous, lead, lead_time_ns, max_age_ns=max_age, speed_tolerance=speed_tolerance)):
        self.model_stop.stopped_lead_id = lead.radarTrackId

    # Reassociation only preserves the model-stop identity. Accumulate a fresh
    # departure after the gap, even if SCC kept the same track ID.
    continuous = (not self.stopped_lead_missing and previous is not None and previous.track_id == lead.radarTrackId
                  and 0 <= dt_ns <= MAX_LEAD_AGE_NS
                  and abs(distance_change - expected_change) <= SCC_RANGE_TOLERANCE)
    self.stopped_lead_sample = StoppedLeadSample(lead.radarTrackId, lead_time_ns, lead.dRel, lead.vRel, lead.yRel)
    self.stopped_lead_missing = False
    if previous is not None and not continuous and not self.correcting_gap:
      self.released_lead_id = None
    if previous is not None and abs(distance_change - expected_change) > 2 * SCC_RANGE_TOLERANCE:
      self.hold_lead_id = None
    if abs(lead.vRel) > SCC_REL_SPEED_TOLERANCE or v_ego > SCC_REL_SPEED_TOLERANCE:
      self.stationary_since_ns = None
    elif not continuous or self.stationary_since_ns is None:
      self.stationary_since_ns = lead_time_ns
    if not continuous or lead.dRel < self.stopped_lead_distance:
      self.stopped_lead_distance = lead.dRel
      self.stopped_lead_travel = 0.0
      self.departure_open_since_ns = None
      self.last_opening_sample_ns = None
    elif dt_ns > 0:
      self.stopped_lead_travel = max(0.0, self.stopped_lead_travel + expected_change)

    if lead.vRel >= MIN_SCC_OPENING_SPEED:
      if self.last_opening_sample_ns is None or lead_time_ns - self.last_opening_sample_ns > MAX_LEAD_AGE_NS:
        self.departure_open_since_ns = lead_time_ns
      self.last_opening_sample_ns = lead_time_ns
    elif (lead.vRel < -SCC_REL_SPEED_TOLERANCE or self.last_opening_sample_ns is None
          or lead_time_ns - self.last_opening_sample_ns > MAX_LEAD_AGE_NS):
      self.departure_open_since_ns = self.last_opening_sample_ns = None
      return False

    distance_moved = lead.dRel - self.stopped_lead_distance
    return (lead.dRel >= SCC_DEPARTURE_GAP and distance_moved + 1e-5 >= MIN_LEAD_DEPARTURE
            and distance_moved <= self.stopped_lead_travel + SCC_RANGE_TOLERANCE
            and lead_time_ns - self.departure_open_since_ns >= SCC_DEPARTURE_CONFIRM_NS)

  def update(self, CS, long_active: bool, lead, lead_time_ns: int, now_ns: int, *,
             model_action=None, model_time_ns=0, resume_requested=False, plan_permits_restart=False, model_creep_ok=False):
    v_ego = CS.vEgo
    if (not long_active or not CS.canValid or CS.gasPressed or CS.brakePressed or CS.regenBraking
        or not math.isfinite(v_ego) or (v_ego > MAX_CREEP_SPEED and not self.model_stop.holding)):
      self.reset()
      return None, False

    v_ego = max(0.0, v_ego)
    age_ns = now_ns - lead_time_ns
    lead_valid = (lead is not None and lead.present and (not self.prefer_scc or lead.radar)
                  and math.isfinite(lead.dRel) and math.isfinite(lead.vRel) and lead.dRel > 0.0
                  and lead_time_ns > 0 and 0 <= age_ns <= MAX_LEAD_AGE_NS)
    recent_queue_lead = (self.last_queue_lead_ns is not None and
                         0 <= now_ns - self.last_queue_lead_ns <= MAX_LEAD_AGE_NS + RESTART_CONFIRM_NS)
    opening_speed = max(0.0, lead.vRel) if lead_valid else 0.0
    scc_lead = lead_valid and self.prefer_scc and lead.radar
    queue_blend = scc_queue_blend(v_ego, lead) if scc_lead else 0.0
    approaching_scc_stop = queue_blend > 0.0 and not CS.standstill
    forward_gear = CS.gearShifter in SCC_FORWARD_GEARS
    stopped_in_forward_gear = CS.standstill and forward_gear
    scc_lead_moved = self._lead_has_moved(lead if scc_lead else None, lead_time_ns, v_ego, stopped_in_forward_gear)
    close_scc_lead = scc_lead and lead.dRel <= QUEUE_LEAD_DISTANCE
    if self.correcting_gap and (not scc_lead or lead.radarTrackId != self.released_lead_id
                                or lead.vRel + v_ego < -MIN_OPENING_SPEED
                                or abs(lead.dRel - self.correction_last_distance) > 2 * SCC_RANGE_TOLERANCE):
      if not scc_lead:
        self.interrupted_scc_sample = self.last_queue_scc_sample
      self.hold = self.hold_requires_radar = True
      self.hold_lead_id = None
      self.released_lead_id = None
      self.correcting_gap = False
      self.correction_interrupted = True
    if self.correcting_gap:
      self.correction_last_distance = lead.dRel
    if self.correcting_gap and scc_lead_moved and plan_permits_restart:
      # Leave stationary gap correction once the tracked lead is confirmed to be moving.
      self.correcting_gap = False
      self.correction_opening_sample = None
    elif (self.correcting_gap and v_ego > CRAWL_STOP_SPEED and lead.vRel >= MIN_OPENING_SPEED
        and lead.dRel >= SCC_DEPARTURE_GAP):
      if self.correction_opening_sample is None:
        self.correction_opening_sample = (lead_time_ns, lead.dRel)
      opening_time_ns, opening_distance = self.correction_opening_sample
      if (lead_time_ns - opening_time_ns >= SCC_DEPARTURE_CONFIRM_NS
          and lead.dRel - opening_distance + 1e-5 >= MIN_LEAD_DEPARTURE):
        self.correcting_gap = False
    else:
      self.correction_opening_sample = None
    # Preserve a confirmed release while the car starts closing the gap at creep speed.
    # The standstill bit may still be set while the first wheel-speed samples arrive.
    if (not scc_lead or lead.radarTrackId != self.released_lead_id or lead.dRel <= STOP_GAP
        or (not self.correcting_gap and (lead.vRel + v_ego < -SCC_REL_SPEED_TOLERANCE or v_ego > MAX_APPROACH_SPEED))):
      self.released_lead_id = None
      self.correcting_gap = False
    creep_released = self.released_lead_id is not None
    if scc_lead and self.interrupted_scc_sample is not None:
      if self.hold and scc_reacquired(self.interrupted_scc_sample, lead, lead_time_ns):
        self.hold_lead_id = lead.radarTrackId
      self.interrupted_scc_sample = None
    lead_speed = max(abs(lead.vLead), abs(v_ego + lead.vRel)) if scc_lead else 0.0
    stopping_scc_lead = (scc_lead and forward_gear and lead_speed <= MIN_OPENING_SPEED and abs(lead.yRel) <= 1.5
                        and ((approaching_scc_stop and lead.vRel < -SCC_REL_SPEED_TOLERANCE)
                             or (self.last_queue_lead_was_close and self.last_queue_scc_sample is not None
                                 and lead.radarTrackId == self.last_queue_scc_sample.track_id)))
    if close_scc_lead or stopping_scc_lead:
      self.last_queue_scc_sample = StoppedLeadSample(lead.radarTrackId, lead_time_ns, lead.dRel, lead.vRel, lead.yRel)

    if lead_valid:
      self.last_queue_lead_ns = lead_time_ns if lead.dRel <= QUEUE_LEAD_DISTANCE or stopping_scc_lead else None
      self.last_queue_lead_was_scc = scc_lead
      self.last_queue_lead_was_close = lead.dRel <= RESTART_GAP or stopping_scc_lead

    # A missing or changing lead cannot clear a confirmed close stop.
    hold_gap = STOP_GAP if approaching_scc_stop or creep_released else RESTART_GAP
    waiting_for_scc = close_scc_lead and CS.standstill and not (scc_lead_moved or creep_released)
    settling_at_stop = (scc_lead and CS.gearShifter in SCC_FORWARD_GEARS and STOP_GAP < lead.dRel < GAP_CORRECTION_START
                        and 0.0 < v_ego <= CRAWL_STOP_SPEED
                        and lead_speed <= SCC_REL_SPEED_TOLERANCE)
    if lead_valid and (lead.dRel <= hold_gap or waiting_for_scc or settling_at_stop):
      if not self.hold and scc_lead:
        self.hold_lead_id = lead.radarTrackId
      self.hold = True
      self.hold_requires_radar |= scc_lead
    if not lead_valid and recent_queue_lead and self.last_queue_lead_was_scc and self.last_queue_lead_was_close:
      if not self.hold:
        self.interrupted_scc_sample = self.last_queue_scc_sample
        sample = self.last_queue_scc_sample
        if sample is not None and sample.distance > QUEUE_LEAD_DISTANCE:
          delay = self.actuator_delay + max(0.0, (now_ns - sample.time_ns) * 1e-9)
          required_brake, _ = stopping_brake(v_ego, CS.aEgo, delay, sample.distance, STOP_GAP)
          self.lost_scc_stop_brake = min(self.brake_limit, max(CRAWL_STOP_DECEL, required_brake))
      self.hold = self.hold_requires_radar = True
    can_correct_gap = (close_scc_lead and queue_blend > 0.0 and CS.standstill and CS.gearShifter == CarState.GearShifter.drive
                       and lead.dRel >= GAP_CORRECTION_START and lead.radarTrackId == self.hold_lead_id
                       and self.stationary_since_ns is not None and plan_permits_restart)
    if self.hold:
      clear = ((scc_lead_moved or can_correct_gap) if self.hold_requires_radar else lead_valid and lead.dRel > RESTART_GAP
               and (opening_speed >= MIN_OPENING_SPEED or lead.dRel > QUEUE_LEAD_DISTANCE))
      if clear:
        if self.last_clear_ns is None or not 0 <= lead_time_ns - self.last_clear_ns <= MAX_LEAD_AGE_NS:
          self.clear_since_ns = lead_time_ns
        self.last_clear_ns = lead_time_ns
        confirm_since_ns = self.clear_since_ns
        if can_correct_gap and not scc_lead_moved:
          confirm_since_ns = max(confirm_since_ns, self.stationary_since_ns)
        confirm_duration_ns = SCC_DEPARTURE_CONFIRM_NS if scc_lead_moved else RESTART_CONFIRM_NS
        # A close stop has already waited for the lead to open up to the departure gap.
        close_stop_departure = (scc_lead_moved and self.stopped_lead_distance <= STOP_GAP
                                and lead.radarTrackId == self.hold_lead_id and lead.vRel >= MIN_SCC_OPENING_SPEED
                                and plan_permits_restart)
        if close_stop_departure:
          confirm_duration_ns = SCC_DEPARTURE_RECHECK_NS
        if lead_time_ns - confirm_since_ns >= confirm_duration_ns:
          if self.hold_requires_radar:
            self.released_lead_id = lead.radarTrackId
            self.correcting_gap = can_correct_gap and not scc_lead_moved
            if self.correcting_gap:
              self.correction_last_distance = lead.dRel
            self.correction_interrupted = False
          self.hold = self.hold_requires_radar = False
          self.hold_lead_id = None
          self.lost_scc_stop_brake = None
      else:
        self.clear_since_ns = None
        self.last_clear_ns = None

    nearly_stopped = should_stop(v_ego, 0.0)
    # Keep a released lead associated while the brakes unload and the lead leaves the queue distance.
    tracked_lead_id = (lead.radarTrackId if scc_lead and lead.radarTrackId >= 0
                       and (close_scc_lead or self.model_stop.holding or creep_released) else None)
    if (stopped_in_forward_gear and tracked_lead_id is not None and close_scc_lead
        and self.stationary_since_ns is not None):
      self.model_stop.recover_stationary_lead(tracked_lead_id, self.stationary_since_ns, lead_time_ns, now_ns)
    # The model also needs time to clear its stop. Retain a confirmed SCC
    # release while new samples from the same lead still show it opening.
    recent_opening = (self.last_opening_sample_ns is not None
                      and 0 <= lead_time_ns - self.last_opening_sample_ns <= MAX_LEAD_AGE_NS)
    confirmed_opening = (creep_released and (not self.correcting_gap or scc_lead_moved) and lead.dRel >= SCC_DEPARTURE_GAP
                         and lead.vRel >= -SCC_REL_SPEED_TOLERANCE and (lead.vRel >= MIN_SCC_OPENING_SPEED or recent_opening))
    scc_opening = not self.hold and confirmed_opening and forward_gear
    # If the confirmed lead stops again before the model clears, close only the
    # remaining measured SCC gap once the model and plan permit it.
    departed_lead_stopped = (self.model_stop.holding and not self.hold and creep_released and not self.correcting_gap
                             and stopped_in_forward_gear and self.model_stop.stopped_lead_id == self.released_lead_id
                             and close_scc_lead and lead.dRel >= SCC_DEPARTURE_GAP and self.stationary_since_ns is not None
                             and lead_time_ns - self.stationary_since_ns >= RESTART_CONFIRM_NS)
    same_stop_lead = not self.model_stop.holding or self.model_stop.stopped_lead_id == tracked_lead_id
    self.scc_restart_lead_id = lead.radarTrackId if scc_opening and same_stop_lead else -1
    scc_departing = scc_opening or (not self.hold and (scc_lead_moved or departed_lead_stopped))
    model_holding = self.model_stop.update(v_ego, now_ns, model_action, model_time_ns, tracked_lead_id,
                                          scc_departing, self.correcting_gap,
                                          resume_requested and not self.hold, plan_permits_restart, scc_opening=scc_opening,
                                          model_creep_ok=model_creep_ok)
    if self.correction_interrupted:
      return (-self.brake_limit if v_ego > 0.0 else 0.0), True
    if model_holding:
      return (0.0 if v_ego == 0.0 else -self.brake_limit), True
    if departed_lead_stopped and not self.hold and plan_permits_restart:
      self.correcting_gap = True
      self.correction_last_distance = lead.dRel
    if not lead_valid or (self.hold_requires_radar and not lead.radar):
      if self.hold:
        brake = self.brake_limit if self.lost_scc_stop_brake is None else self.lost_scc_stop_brake
        return (0.0 if v_ego == 0.0 else -brake), nearly_stopped
      return (0.0, nearly_stopped) if recent_queue_lead else (None, False)

    stopped_in_queue = not scc_lead and lead.dRel <= QUEUE_LEAD_DISTANCE and opening_speed < MIN_OPENING_SPEED
    stop = nearly_stopped and (self.hold or stopped_in_queue)

    # A zero acceleration cap would only coast, or let the stopping state
    # ramp the brakes from zero while the car is already inside the target gap.
    if scc_lead and lead.dRel <= STOP_GAP and v_ego > 0.0:
      return -self.brake_limit, nearly_stopped

    # Budget travel during the actuation lag, assuming the lead could stop now.
    # Keep the vehicle's existing stop-braking limit and let the usual planner request more if needed.
    delay = self.actuator_delay + age_ns * 1e-9
    if stopping_scc_lead:
      delay += RESTART_CONFIRM_NS * 1e-9  # Reserve time for the brake request to build.
    required_brake, travel_during_delay = stopping_brake(v_ego, 0.0 if CS.standstill else CS.aEgo, delay, lead.dRel, STOP_GAP)
    remaining = max(lead.dRel - STOP_GAP - travel_during_delay, 0.01)
    if required_brake >= self.brake_limit / 2.0:
      return -min(required_brake, self.brake_limit), stop
    if settling_at_stop:
      # Settle just outside the target before the close-range brake is needed.
      self.correcting_gap = False
      self.released_lead_id = None
      return -min(self.brake_limit, max(CRAWL_STOP_DECEL, required_brake)), True
    if self.hold or stop:
      return 0.0, stop

    if self.correcting_gap:
      approach_speed = min(GAP_CORRECTION_SPEED, remaining / GAP_CORRECTION_TAPER)
      return (approach_speed - v_ego) / CREEP_RESPONSE_TIME, False

    transition = min(1.0, max(0.0, (lead.dRel - QUEUE_LEAD_DISTANCE) / RESTART_GAP))
    if approaching_scc_stop:
      # Start easing down to crawl speed before the close-range guard intervenes.
      stopped_lead_weight = max(0.0, 1.0 - lead_speed / MIN_OPENING_SPEED)
      brake_weight = min(1.0, max(0.0, (required_brake - COMFORT_BRAKE_START) / (COMFORT_BRAKE_FULL - COMFORT_BRAKE_START)))
      speed_brake = (v_ego - remaining / GAP_CORRECTION_TAPER) / CREEP_RESPONSE_TIME
      comfort_brake = max(required_brake * brake_weight, speed_brake) * stopped_lead_weight * queue_blend * (1.0 - transition)
      if comfort_brake > 0.0:
        return -comfort_brake, False

    speed_error = opening_speed
    if queue_blend > 0.0:
      standstill_gap = STOP_GAP + (1.0 - queue_blend) * (QUEUE_LEAD_DISTANCE - STOP_GAP)
      desired_gap = standstill_gap + scc_following_time(CS.cruiseState.leadDistanceBars) * v_ego
      excess_gap = max(0.0, lead.dRel - desired_gap - travel_during_delay)
      extra_speed = min(MAX_APPROACH_SPEED, excess_gap / CREEP_RESPONSE_TIME)
      speed_error = max(0.0, lead.vRel + extra_speed)
      if approaching_scc_stop:
        approach_speed = min(MAX_APPROACH_SPEED, remaining / CREEP_RESPONSE_TIME)
        speed_error = max(speed_error, approach_speed - v_ego)
    creep_accel = min(MAX_CREEP_ACCEL, speed_error / CREEP_RESPONSE_TIME)
    if queue_blend > 0.0 and CS.standstill and (scc_lead_moved or creep_released):
      transition = 0.0
    limit = creep_accel + transition * (ACCEL_MAX - creep_accel)
    return limit if limit < ACCEL_MAX else None, False


def stinger_scc_approach_accel_cap(CS, CP, lead, age_ns):
  # Shape a rolling approach. Standstill and release belong to the plan and LongControl.
  v_ego = CS.vEgo
  if (CS.standstill or not 0.0 < v_ego <= MAX_CREEP_SPEED or lead is None or not 0 <= age_ns <= MAX_LEAD_AGE_NS
      or CS.gasPressed or CS.brakePressed or CS.regenBraking):
    return None
  queue_blend = scc_queue_blend(v_ego, lead)
  if queue_blend <= 0.0:
    return None

  brake_limit = -CP.stopAccel
  if lead.dRel <= STOP_GAP:
    return -brake_limit

  lead_speed = max(abs(lead.vLead), abs(v_ego + lead.vRel))
  forward_gear = CS.gearShifter in SCC_FORWARD_GEARS
  delay_ns = age_ns
  if forward_gear and lead_speed <= MIN_OPENING_SPEED and abs(lead.yRel) <= 1.5 and lead.vRel < -SCC_REL_SPEED_TOLERANCE:
    delay_ns += BRAKE_BUILDUP_NS
  delay = CP.longitudinalActuatorDelay + DT_MDL + delay_ns * 1e-9
  required_brake, travel_during_delay = stopping_brake(v_ego, CS.aEgo, delay, lead.dRel, STOP_GAP)
  if required_brake >= brake_limit / 2.0:
    return -min(required_brake, brake_limit)
  if forward_gear and lead.dRel < GAP_CORRECTION_START and v_ego <= CRAWL_STOP_SPEED and lead_speed <= SCC_REL_SPEED_TOLERANCE:
    return -min(brake_limit, max(CRAWL_STOP_DECEL, required_brake))

  remaining = max(lead.dRel - STOP_GAP - travel_during_delay, 0.01)
  transition = min(1.0, max(0.0, (lead.dRel - QUEUE_LEAD_DISTANCE) / QUEUE_ACCEL_TRANSITION_DISTANCE))
  stopped_lead_weight = max(0.0, 1.0 - lead_speed / MIN_OPENING_SPEED)
  brake_weight = min(1.0, max(0.0, (required_brake - COMFORT_BRAKE_START) / (COMFORT_BRAKE_FULL - COMFORT_BRAKE_START)))
  speed_brake = (v_ego - remaining / GAP_CORRECTION_TAPER) / CREEP_RESPONSE_TIME
  comfort_brake = max(required_brake * brake_weight, speed_brake) * stopped_lead_weight * queue_blend * (1.0 - transition)
  if comfort_brake > 0.0:
    return -comfort_brake

  standstill_gap = STOP_GAP + (1.0 - queue_blend) * (QUEUE_LEAD_DISTANCE - STOP_GAP)
  desired_gap = standstill_gap + scc_following_time(CS.cruiseState.leadDistanceBars) * v_ego
  excess_gap = max(0.0, lead.dRel - desired_gap - travel_during_delay)
  extra_speed = min(MAX_APPROACH_SPEED, excess_gap / CREEP_RESPONSE_TIME)
  approach_speed = min(MAX_APPROACH_SPEED, remaining / CREEP_RESPONSE_TIME)
  speed_error = max(0.0, lead.vRel + extra_speed, approach_speed - v_ego)
  creep_accel = min(MAX_CREEP_ACCEL, speed_error / CREEP_RESPONSE_TIME)
  limit = creep_accel + transition * (ACCEL_MAX - creep_accel)
  return limit if limit < ACCEL_MAX else None
