import math

from opendbc.car.interfaces import ACCEL_MAX
from opendbc.car.structs import CarState
from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.car.scc_following import scc_following_time

MIN_GAP = 2.5  # m, measured from the front bumper
STOP_GAP = MIN_GAP + 0.5  # Reserve for measurement and actuation error.
GAP_CORRECTION_START = STOP_GAP + 0.2
MAX_CREEP_SPEED = 10.0 * CV.KPH_TO_MS
QUEUE_LEAD_DISTANCE = 6.0
QUEUE_ACCEL_TRANSITION_DISTANCE = 2.5
QUEUE_FULL_SPEED = 5.0 * CV.KPH_TO_MS
QUEUE_BLEND_END_SPEED = 15.0 * CV.KPH_TO_MS
MAX_CREEP_ACCEL = 0.5  # m/s² behind a nearby lead
MAX_APPROACH_SPEED = 0.5  # m/s of extra closing speed
GAP_CORRECTION_TAPER = 2.2  # s of remaining travel to start tapering creep speed
CRAWL_STOP_SPEED = 0.12  # m/s, just above the wheel-speed standstill threshold
CRAWL_STOP_DECEL = 0.30  # m/s², initial request for a gentle stop
COMFORT_BRAKE_START = 0.30  # m/s² of required braking before starting a gentle approach correction
COMFORT_BRAKE_FULL = 0.45  # m/s² of required braking before full blending
MIN_OPENING_SPEED = 0.2  # m/s
SCC_REL_SPEED_TOLERANCE = 0.05  # m/s, half a step of the SCC relative speed signal
CREEP_RESPONSE_TIME = 1.0
MAX_LEAD_AGE_NS = round(3 * DT_MDL * 1e9)
BRAKE_BUILDUP_NS = round(5 * DT_MDL * 1e9)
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


def stopping_brake(v_ego, a_ego, delay, distance, stop_gap):
  accel = min(max(a_ego, 0.0), ACCEL_MAX) if math.isfinite(a_ego) else 0.0
  speed_after_delay = v_ego + accel * delay
  travel_during_delay = 0.5 * (v_ego + speed_after_delay) * delay
  remaining = max(distance - stop_gap - travel_during_delay, 0.01)
  return speed_after_delay ** 2 / (2.0 * remaining), travel_during_delay


def stinger_rolling_brake(cs, cp, lead, age_ns) -> float | None:
  """Return the required deceleration magnitude during a rolling approach to a stopped SCC lead."""
  if (cs.standstill or cs.cruiseState.standstill or cs.gearShifter not in SCC_FORWARD_GEARS
      or not CRAWL_STOP_SPEED < cs.vEgo <= MAX_CREEP_SPEED or not math.isfinite(cs.aEgo)
      or not 0 <= age_ns <= MAX_LEAD_AGE_NS):
    return None
  if lead is None or not lead.present or not lead.radar:
    return None
  if not (STOP_GAP < lead.dRel <= QUEUE_LEAD_DISTANCE + QUEUE_ACCEL_TRANSITION_DISTANCE and abs(lead.yRel) <= 1.5
          and lead.vRel < -SCC_REL_SPEED_TOLERANCE and abs(lead.vLead) <= MIN_OPENING_SPEED
          and abs(cs.vEgo + lead.vRel) <= MIN_OPENING_SPEED):
    return None

  delay = cp.longitudinalActuatorDelay + DT_MDL + (age_ns + BRAKE_BUILDUP_NS) * 1e-9
  required, _ = stopping_brake(cs.vEgo, cs.aEgo, delay, lead.dRel, STOP_GAP)
  # Leave the existing hard-braking branch of the SCC approach cap in control.
  return required if required < -cp.stopAccel / 2.0 else None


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
