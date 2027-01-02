import math

from opendbc.car.interfaces import ACCEL_MAX
from opendbc.car.structs import CarState
from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL

MIN_GAP = 2.5  # m, measured from the front bumper
STOP_GAP = MIN_GAP + 0.5  # Reserve for measurement and actuation error.
STOP_GAP_MAX = STOP_GAP + 0.5  # Accept a natural stop up to half a metre early.
GAP_CORRECTION_START = STOP_GAP + 0.2
MAX_CREEP_SPEED = 10.0 * CV.KPH_TO_MS
QUEUE_LEAD_DISTANCE = 6.0
QUEUE_ACCEL_TRANSITION_DISTANCE = 2.5
QUEUE_FULL_SPEED = 5.0 * CV.KPH_TO_MS
QUEUE_BLEND_END_SPEED = 15.0 * CV.KPH_TO_MS
GAP_CORRECTION_TAPER = 2.2  # s of remaining travel to start tapering creep speed
CRAWL_STOP_SPEED = 0.12  # m/s, just above the wheel-speed standstill threshold
CRAWL_STOP_DECEL = 0.30  # m/s², initial request for a gentle stop
COMFORT_BRAKE_START = 0.30  # m/s² of required braking before starting a gentle approach correction
COMFORT_BRAKE_FULL = 0.45  # m/s² of required braking before full blending
MIN_OPENING_SPEED = 0.2  # m/s
SCC_REL_SPEED_TOLERANCE = 0.05  # m/s, half a step of the SCC relative speed signal
CREEP_RESPONSE_TIME = 1.0
BRAKE_BUILDUP_TIME = 5 * DT_MDL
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


def stinger_scc_control_lead(sm, v_ego):
  # The Stinger controller's radarTracks come from the isolated factory SCC.
  # radarState is published on the model clock and can lag this sample.
  tracks = sm['radarTracks'].points
  lead_time_ns = sm.logMonoTime['radarTracks']
  if len(tracks) != 1 or not stinger_radar_is_valid(sm, 'radarTracks') or lead_time_ns <= 0:
    return None, lead_time_ns
  point = tracks[0]
  lead = log.RadarState.LeadData.new_message(present=True, radar=True, radarTrackId=point.trackId, dRel=point.dRel,
                                            yRel=point.yRel, vRel=point.vRel, vLead=v_ego + point.vRel)
  return lead, lead_time_ns


def motion_during_delay(closing_speed, a_ego, delay):
  accel = min(max(a_ego, 0.0), ACCEL_MAX) if math.isfinite(a_ego) else 0.0
  speed_after_delay = closing_speed + accel * delay
  return speed_after_delay, 0.5 * (closing_speed + speed_after_delay) * delay


def decel_for_distance(speed, remaining):
  return speed ** 2 / (2.0 * max(remaining, 0.01))


def stopping_brake(closing_speed, a_ego, delay, distance, stop_gap):
  """Deceleration needed to match the lead's speed before reaching the reserved gap."""
  speed_after_delay, travel_during_delay = motion_during_delay(closing_speed, a_ego, delay)
  return decel_for_distance(speed_after_delay, distance - stop_gap - travel_during_delay), travel_during_delay


def stinger_stop_gap(cs, cp, lead, age_ns) -> float | None:
  """Predict the remaining gap after a gentle stop behind a stationary SCC target."""
  if (cs.standstill or cs.cruiseState.standstill or cs.gearShifter not in SCC_FORWARD_GEARS
      or not 0.0 < cs.vEgo <= MAX_CREEP_SPEED or not math.isfinite(cs.aEgo) or age_ns < 0):
    return None
  if lead is None or not lead.present or not lead.radar:
    return None
  if not (STOP_GAP < lead.dRel <= QUEUE_LEAD_DISTANCE + QUEUE_ACCEL_TRANSITION_DISTANCE and abs(lead.yRel) <= 1.5
          and lead.vRel < -SCC_REL_SPEED_TOLERANCE and abs(lead.vLead) <= MIN_OPENING_SPEED
          and abs(cs.vEgo + lead.vRel) <= MIN_OPENING_SPEED):
    return None

  delay = cp.longitudinalActuatorDelay + DT_MDL + age_ns * 1e-9 + BRAKE_BUILDUP_TIME
  speed, travel = motion_during_delay(cs.vEgo, cs.aEgo, delay)
  gap = lead.dRel - travel
  # Leave the existing hard-braking branch of stinger_scc_approach_brake in control.
  if decel_for_distance(speed, gap - STOP_GAP) >= -cp.stopAccel / 2.0:
    return None
  return gap - speed ** 2 / (2.0 * CRAWL_STOP_DECEL)


def stinger_scc_approach_brake(CS, CP, lead, age_ns):
  # Shape a rolling approach. Standstill and release belong to the plan and LongControl.
  v_ego = CS.vEgo
  if (CS.standstill or not 0.0 < v_ego <= MAX_CREEP_SPEED or lead is None or age_ns < 0
      or CS.gasPressed or CS.brakePressed or CS.regenBraking):
    return None
  queue_blend = scc_queue_blend(v_ego, lead)
  if queue_blend <= 0.0:
    return None

  brake_limit = -CP.stopAccel
  if lead.dRel <= STOP_GAP:
    return -brake_limit

  lead_speed = max(abs(lead.vLead), abs(v_ego + lead.vRel))
  # Keep the close-gap protection above and allow for a stationary target
  # within the SCC speed resolution when creeping.
  if lead.vRel >= 0.0 and lead_speed > SCC_REL_SPEED_TOLERANCE:
    return None

  forward_gear = CS.gearShifter in SCC_FORWARD_GEARS
  delay = CP.longitudinalActuatorDelay + DT_MDL + age_ns * 1e-9
  stopped_lead = forward_gear and lead_speed <= MIN_OPENING_SPEED and abs(lead.yRel) <= 1.5 and lead.vRel < -SCC_REL_SPEED_TOLERANCE
  if stopped_lead:
    delay += BRAKE_BUILDUP_TIME
  closing_speed = v_ego if lead_speed <= SCC_REL_SPEED_TOLERANCE else min(v_ego, -lead.vRel)
  required_brake, travel_during_delay = stopping_brake(closing_speed, CS.aEgo, delay, lead.dRel, STOP_GAP)
  if required_brake >= brake_limit / 2.0:
    return -min(required_brake, brake_limit)
  if forward_gear and lead.dRel < GAP_CORRECTION_START and v_ego <= CRAWL_STOP_SPEED and lead_speed <= SCC_REL_SPEED_TOLERANCE:
    return -min(brake_limit, max(CRAWL_STOP_DECEL, required_brake))

  gap = lead.dRel - travel_during_delay
  remaining = max(gap - STOP_GAP, 0.01)
  stopped_lead_weight = max(0.0, 1.0 - lead_speed / MIN_OPENING_SPEED)
  brake_weight = min(1.0, max(0.0, (required_brake - COMFORT_BRAKE_START) / (COMFORT_BRAKE_FULL - COMFORT_BRAKE_START)))
  distance = lead.dRel
  if stopped_lead:
    # Aim for the middle of the band until braking takes effect. Only the
    # extra margin fades, never the response delay or the required brake.
    applied = min(1.0, max(0.0, -CS.aEgo / CRAWL_STOP_DECEL)) if math.isfinite(CS.aEgo) else 0.0
    reserve = 0.5 * (STOP_GAP_MAX - STOP_GAP) * (1.0 - applied)
    early_brake = min(brake_limit / 2.0, decel_for_distance(closing_speed, remaining - reserve))
    required_brake = max(required_brake, early_brake)
    # Taper creep sooner as the projected range moves inside the band.
    remaining = max(0.0, remaining - max(0.0, STOP_GAP_MAX - gap))
    distance = gap

  transition = min(1.0, max(0.0, (distance - QUEUE_LEAD_DISTANCE) / QUEUE_ACCEL_TRANSITION_DISTANCE))
  speed_brake = (closing_speed - remaining / GAP_CORRECTION_TAPER) / CREEP_RESPONSE_TIME
  comfort_brake = max(required_brake * brake_weight, speed_brake) * stopped_lead_weight * queue_blend * (1.0 - transition)
  if comfort_brake > 0.0:
    return -comfort_brake
  return None


def stinger_long_control_ready(CS) -> bool:
  return (CS.canValid and not CS.carNotReady and not CS.accFaulted and not CS.stockAeb
          and CS.cruiseState.available and not CS.cruiseState.nonAdaptive)
