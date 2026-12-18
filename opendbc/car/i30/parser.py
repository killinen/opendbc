from dataclasses import replace
from functools import reduce
from operator import xor

from opendbc.can import CANParser
from opendbc.can.dbc import SignalType
from opendbc.car.crc import CRC8BODY, _gen_crc8_table, mk_crc8_fun

pedal_crc = mk_crc8_fun(CRC8BODY, init_crc=0xff)
trqi_crc = mk_crc8_fun(_gen_crc8_table(0x07))
COUNTERS = {"CF_Ems_Alive2", "CF_Mdps_AliveCnt", "AliveCounter", "MsgCount", "COUNTER_PEDAL",
            "IOStatus_Counter", "FaultStatus_Counter", "VoltageStatus_Counter", "McuStatus_Counter"}


def checksum_ok(bus, addr, data):
  if bus == 0:
    if addr in (0x081, 0x260):
      return sum((b >> 4) + (b & 15) for b in data) % 16 == 0
    if addr == 0x165:
      return reduce(xor, data) == 0
    if addr == 0x2b0:
      folded = reduce(xor, data)
      return folded >> 4 == folded & 15
  else:
    if addr == 0x201:
      return pedal_crc(data[-2::-1]) == data[-1]
    if addr in (0x241, 0x242, 0x243, 0x245, 0x246):
      return trqi_crc(addr.to_bytes(2, "little") + data[:-1]) == data[-1]
  return True


class I30Parser(CANParser):
  """Reject malformed frames before they can refresh a signal or its timestamp."""
  def __init__(self, dbc_name, messages, bus):
    super().__init__(dbc_name, messages, bus)
    self.valid = False
    self.rejected = set()
    for state in self.message_states.values():
      # Use the standard counter checks without mutating the shared DBC.
      state.signals = [replace(s, type=SignalType.COUNTER) if s.name in COUNTERS else s for s in state.signals]

  def update(self, strings, sendcan=False):
    batches = []
    for t, frames in strings:
      accepted = []
      for addr, data, src in frames:
        if src != self.bus:
          continue
        if addr in self.addresses:
          if len(data) != self.message_states[addr].size or not checksum_ok(src, addr, data):
            self.rejected.add(addr)
            continue
          self.rejected.discard(addr)
        accepted.append((addr, data, src))
      batches.append((t, accepted))
    updated = super().update(batches, sendcan)
    # Upstream can_valid advances debounce on read. Sample once per update for both gear and CI.
    self.valid = super().can_valid and not any(not self.message_states[a].ignore_alive for a in self.rejected)
    return updated

  @property
  def can_valid(self):
    return self.valid
