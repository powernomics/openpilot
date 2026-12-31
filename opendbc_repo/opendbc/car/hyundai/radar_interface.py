import math

from opendbc.can import CANParser
from opendbc.can.parser import MAX_BAD_COUNTER
from opendbc.car import Bus, structs
from opendbc.car.interfaces import RadarInterfaceBase
from opendbc.car.hyundai.values import CAR, DBC, HyundaiFlags

RADAR_START_ADDR = 0x500
RADAR_MSG_COUNT = 32
SCC11_ADDR = 0x420
SCC11_LEN = 8


def uses_stinger_scc(CP) -> bool:
  return CP.carFingerprint == CAR.KIA_STINGER and CP.openpilotLongitudinalControl and bool(CP.flags & HyundaiFlags.CAMERA_SCC)


def scc11_valid(parser: CANParser, now: int, can_timeout: bool) -> bool:
  # Stock per-message checks, without advancing the parser's aggregate fault counter.
  msg = parser.message_states[SCC11_ADDR]
  return msg.valid(now, can_timeout) and msg.counter_fail < MAX_BAD_COUNTER


# POC for parsing corner radars: https://github.com/commaai/openpilot/pull/24221/


def get_radar_can_parser(CP):
  if Bus.radar not in DBC[CP.carFingerprint]:
    return None

  messages = [(f"RADAR_TRACK_{addr:x}", 50) for addr in range(RADAR_START_ADDR, RADAR_START_ADDR + RADAR_MSG_COUNT)]
  return CANParser(DBC[CP.carFingerprint][Bus.radar], messages, 1)


class RadarInterface(RadarInterfaceBase):
  def __init__(self, CP, *, scc_can2: CANParser | None = None):
    super().__init__(CP)
    self.use_scc = uses_stinger_scc(CP)
    if self.use_scc:
      # CAN0 carries our own longitudinal commands. The factory SCC is on CAN2.
      self.shared_scc = scc_can2 is not None
      self.rcp = scc_can2 if self.shared_scc else CANParser(DBC[CP.carFingerprint][Bus.pt], [("SCC11", 50)], 2)
      self.trigger_msg = SCC11_ADDR
    else:
      self.rcp = None if CP.radarUnavailable else get_radar_can_parser(CP)
      self.trigger_msg = RADAR_START_ADDR + RADAR_MSG_COUNT - 1

  def update(self, can_strings):
    if not self.use_scc:
      return super().update(can_strings)

    if not can_strings:
      # Card handles gaps in the entire CAN stream.
      return None

    # The SCC runs at 50 Hz; radarTracks and modelV2 run at 20 Hz.
    if not self.shared_scc:  # Standalone radar replay without a vehicle interface.
      scc_frames = [(timestamp, [frame for frame in frames if frame[0] == SCC11_ADDR and len(frame[1]) == SCC11_LEN])
                    for timestamp, frames in can_strings]
      self.rcp.update(scc_frames)
    self.frame += 1
    if self.frame % 5:
      return None

    ret = structs.RadarData()
    msg = self.rcp.vl["SCC11"]
    distance = msg["ACC_ObjDist"]
    if (not scc11_valid(self.rcp, can_strings[-1][0], self.rcp.bus_timeout)
        or not msg["ObjValid"] or not msg["ACC_ObjStatus"] or not 0 < distance < 204.7):
      self.pts.clear()
      return ret

    point = self.pts.get(0)
    if point is None or abs(distance - point.dRel) > 5.0:
      point = structs.RadarData.RadarPoint(trackId=self.track_id)
      self.pts[0] = point
      self.track_id += 1
    point.dRel = distance
    point.yRel = -msg["ACC_ObjLatPos"]
    point.vRel = msg["ACC_ObjRelSpd"]
    ret.points = [point]
    return ret

  def _update(self, rcp, updated_messages):
    ret = structs.RadarData()
    if not rcp.can_valid:
      ret.errors.canError = True

    for addr in range(RADAR_START_ADDR, RADAR_START_ADDR + RADAR_MSG_COUNT):
      msg = rcp.vl[f"RADAR_TRACK_{addr:x}"]

      if addr not in self.pts:
        self.pts[addr] = structs.RadarData.RadarPoint()
        self.pts[addr].trackId = self.track_id
        self.track_id += 1

      valid = msg['STATE'] in (3, 4)
      if valid:
        azimuth = math.radians(msg['AZIMUTH'])
        self.pts[addr].dRel = math.cos(azimuth) * msg['LONG_DIST']
        self.pts[addr].yRel = 0.5 * -math.sin(azimuth) * msg['LONG_DIST']
        self.pts[addr].vRel = msg['REL_SPEED']

      else:
        del self.pts[addr]

    ret.points = list(self.pts.values())
    return ret
