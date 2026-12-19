import math

from opendbc.can import CANParser
from opendbc.can.parser import MAX_BAD_COUNTER
from opendbc.car import Bus, structs
from opendbc.car.interfaces import RadarInterfaceBase
from opendbc.car.hyundai.values import DBC, HyundaiFlags

RADAR_START_ADDR = 0x500
RADAR_MSG_COUNT = 32
SCC11_ADDR = 0x420
SCC11_LEN = 8
SCC11_TIMEOUT_NS = 100_000_000


def get_fresh_scc11_parser(parsers: tuple[CANParser, ...], timestamp: int) -> CANParser | None:
  for parser in parsers:
    message = parser.message_states.get(SCC11_ADDR)
    if (message is not None and message.timestamps and message.timestamps[-1] > 0 and message.counter_fail < MAX_BAD_COUNTER
        and 0 <= timestamp - message.timestamps[-1] <= SCC11_TIMEOUT_NS):
      return parser
  return None

# POC for parsing corner radars: https://github.com/commaai/openpilot/pull/24221/


def get_radar_can_parser(CP):
  if Bus.radar not in DBC[CP.carFingerprint]:
    return None

  messages = [(f"RADAR_TRACK_{addr:x}", 50) for addr in range(RADAR_START_ADDR, RADAR_START_ADDR + RADAR_MSG_COUNT)]
  return CANParser(DBC[CP.carFingerprint][Bus.radar], messages, 1)


class RadarInterface(RadarInterfaceBase):
  def __init__(self, CP):
    super().__init__(CP)
    self.use_scc = bool(CP.flags & HyundaiFlags.STINGER_SCC_LEAD)
    if self.use_scc:
      primary_bus = 2 if CP.flags & HyundaiFlags.CAMERA_SCC else 0
      # In alpha, CAN0 carries openpilot's SCC output. Read only the isolated factory source.
      scc_buses = (primary_bus,) if CP.openpilotLongitudinalControl else (primary_bus, 2 - primary_bus)
      self.scc_parsers = tuple(CANParser(DBC[CP.carFingerprint][Bus.pt], [("SCC11", 50)], bus)
                               for bus in scc_buses)
      self.rcp = self.scc_parsers[0]
      self.trigger_msg = SCC11_ADDR
    else:
      self.rcp = None if CP.radarUnavailable else get_radar_can_parser(CP)
      self.trigger_msg = RADAR_START_ADDR + RADAR_MSG_COUNT - 1

  def update(self, can_strings):
    if not self.use_scc:
      return super().update(can_strings)

    if not can_strings:
      # Card handles gaps in the entire CAN stream. Check SCC age on the next received timestamp.
      return None

    # The SCC runs at 50 Hz; radarTracks and modelV2 run at 20 Hz.
    scc_frames = [(timestamp, [frame for frame in frames if frame[0] == SCC11_ADDR and len(frame[1]) == SCC11_LEN])
                  for timestamp, frames in can_strings]
    for parser in self.scc_parsers:
      parser.update(scc_frames)
    self.frame += 1
    if self.frame % 5:
      return None

    active_parser = get_fresh_scc11_parser(self.scc_parsers, can_strings[-1][0])
    if active_parser is not self.rcp:
      self.pts.clear()
      self.rcp = active_parser
    if active_parser is None:
      return structs.RadarData()
    return self._update(active_parser, ())

  def _update(self, rcp, updated_messages):
    ret = structs.RadarData()
    can_valid = rcp.can_valid

    if self.use_scc:
      msg = rcp.vl["SCC11"]
      distance = msg["ACC_ObjDist"]
      if not can_valid or not msg["ObjValid"] or not msg["ACC_ObjStatus"] or not 0 < distance < 204.7:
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

    ret.errors.canError = not can_valid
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
