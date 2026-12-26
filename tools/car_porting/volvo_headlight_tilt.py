#!/usr/bin/env python3
"""Headlight levelling test for the Volvo XC40 with the FlexRay box: do the headlights follow the body tilt that VCU1
sends in FlexRay frame 59 (bits 36-47; higher = nose up)?

The box replaces frame 59 from VCU1 with the same frame and a changed tilt, in steps, while someone watches the low
beam on a wall. Parked only, with openpilot stopped: the panda runs in ALL_OUTPUT with passthrough, so the car's own
CAN is forwarded as usual, and nothing is sent anywhere but to the box on bus 1.

Safety:
  - it checks the car is in P and not moving before it starts, and stops if that changes
  - every genuine frame's checksum must check out before one is replaced: if the layout is not what this expects,
    it sends nothing
  - if this stops for any reason, the box stops replacing frames by itself within 0.3 s (no host heartbeat)

Run on the comma, with openpilot stopped:  PYTHONPATH=/data/openpilot python3 volvo_headlight_tilt.py
Then reboot the comma, which starts openpilot again.
"""
import argparse
import struct
import subprocess
import sys
import time

TARGET = 59          # VCU1's frame with the body tilt
TRIGGER = 58         # the slot before it: the box arms the replacement at its end
SRC_ECU = 1          # forwarded frames: received from the ECU side (VCU1)
SRC_INJECTED = 2     # forwarded frames: the copy the box sent instead
SOURCE_MASK_FR1 = 0x08
DIRECTION_TO_FR2 = 1  # replace what goes to the vehicle side
PHASES = 4           # one channel per cycle % 4: each payload has 20 ms to arrive
PAYLOAD_ID_BASE = 0x700
COUNTER_STEP = 2     # the counter goes up once in about 2 cycles, so in 4 cycles by about 2
MAX_OFFSET = 800     # tilt counts; one person in the back seat is about +9, +-100 moves the low beam about 0.15 deg

# (what to watch for, tilt offset, seconds)
STEPS = [
  ("no change (box replacing frames, same tilt)", 0, 20),
  ("nose UP (like 5 people in the back): the lights should go DOWN", +50, 20),
  ("no change", 0, 20),
  ("nose DOWN: the lights should go UP", -50, 20),
  ("no change", 0, 20),
  ("nose UP more (like 10 people in the back): the lights should go DOWN", +100, 20),
  ("no change", 0, 20),
  ("nose DOWN more: the lights should go UP", -100, 20),
  ("no change", 0, 20),
]


def make_steps(offsets: list[int], seconds: float) -> list[tuple[str, int, float]]:
  """each offset for `seconds`, with no change before, between and after"""
  if any(abs(o) > MAX_OFFSET for o in offsets):
    raise ValueError(f"offsets are limited to +-{MAX_OFFSET}")
  steps = [("no change", 0, seconds)]
  for o in offsets:
    steps += [(f"tilt {o:+d}", o, seconds), ("no change", 0, seconds)]
  return steps

# Frame 59 checksum, byte 3: CRC-8 with polynomial 0x1D over bytes 5 and 4, XOR a value for each counter (byte 4 bits
# 4-7, counts 0 to 14). Found from 36049 frames of a drive, all of which match.
CRC_XOR = (0x2e, 0x7e, 0x8e, 0xde, 0x73, 0x23, 0xd3, 0x83, 0x94, 0xc4, 0x34, 0x64, 0xc9, 0x99, 0x69)
COUNTER_MAX = len(CRC_XOR)

# box protocol (docs/canfd_protocol.md in the firmware)
CANID_HEARTBEAT = 0x1FFFF000
CANID_INVENTORY = 0x1FFFF003
CANID_CMD = 0x1FFFF010
CANID_CMD_ACK = 0x1FFFF011
CANID_HOST_HEARTBEAT = 0x1FFFF012
PROTO_VERSION = 0x13
CMD_INJECTOR_ENABLE = 0x02
CMD_CHANNEL_CONFIGURE = 0x03
CMD_CHANNEL_UNCONFIGURE = 0x04
CMD_SUBSCRIBE = 0x05
CMD_GET_INVENTORY = 0x0B
SUB_MODE_REPLACE = 2
HB_FLAG_MITM = 0x01
BOX_BUS = 1
ALL_CYCLES = 2**64 - 1


def crc8_1d(data) -> int:
  crc = 0
  for byte in data:
    crc ^= byte
    for _ in range(8):
      crc = ((crc << 1) ^ 0x1D) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
  return crc


def counter(frame: bytes) -> int:
  return frame[4] >> 4


def tilt(frame: bytes) -> int:
  return ((frame[4] & 0x0F) << 8) | frame[5]


def checksum_ok(frame: bytes) -> bool:
  return counter(frame) < COUNTER_MAX and frame[3] == crc8_1d((frame[5], frame[4])) ^ CRC_XOR[counter(frame)]


def build_payload(genuine: bytes, offset: int, counter_step: int) -> bytes:
  """The first 8 bytes of frame 59 for a later cycle: tilt + offset, counter + counter_step, new checksum"""
  if not checksum_ok(genuine):
    raise ValueError(f"frame {TARGET} checksum doesn't match: {genuine[:8].hex()}")
  out = bytearray(genuine[:8])
  value = min(max(tilt(genuine) + offset, 0), 0xFFF)
  out[4] = (((counter(genuine) + counter_step) % COUNTER_MAX) << 4) | (value >> 8)
  out[5] = value & 0xFF
  out[3] = crc8_1d((out[5], out[4])) ^ CRC_XOR[out[4] >> 4]
  return bytes(out)


def channel_configure_args(target: int, trigger: int, phase: int, payload_id: int) -> bytes:
  """CHANNEL_CONFIGURE schema 3.0: replace target from the ECU side in cycles where cycle % 4 == phase"""
  fields = struct.pack("<HHBBBBBBBBH", target, trigger, SOURCE_MASK_FR1, DIRECTION_TO_FR2, PHASES - 1, phase,
                       0, 0, 0, 0, payload_id)
  return bytes([0x30, len(fields)]) + fields


def parse_inventory(data: bytes) -> dict[int, tuple[int, int, int]]:
  """INVENTORY: [source][flags][count] + count x {u16 frame_id, u8 words, u8 flags, u64 data cycles, u64 null cycles}
  -> frame ID: (payload length, data cycles, null cycles)"""
  if len(data) < 3 or len(data) < 3 + 20 * data[2]:
    return {}
  out = {}
  for i in range(data[2]):
    frame_id, words, _, cycles, nulls = struct.unpack_from("<HBBQQ", data, 3 + 20 * i)
    out[frame_id] = (2 * words, cycles, nulls)
  return out


def check_schedule(inventory: dict[int, dict[int, tuple[int, int, int]]], target: int) -> int:
  """inventory: source -> frame ID -> (length, data cycles, null cycles). The trigger, the slot before target, must
  have a frame (data or null) in every cycle target has data in, and target must be in all 64 cycles, so all four
  channels have frames to replace"""
  cycles = inventory.get(SRC_ECU, {}).get(target, (0, 0, 0))[1]
  if cycles != ALL_CYCLES:
    raise ValueError(f"frame {target} from VCU1 isn't in every cycle (cycles {cycles:#018x})")
  trigger = target - 1
  seen = 0
  for frames in inventory.values():
    _, data, nulls = frames.get(trigger, (0, 0, 0))
    seen |= data | nulls
  if seen & cycles != cycles:
    raise ValueError(f"slot {trigger} is empty in some cycles of frame {target} (cycles {seen:#018x})")
  return trigger


# ---------------------------------------------------------------- the comma side, not unit tested

def forwarded(address: int):
  """(source, frame ID, cycle) of a forwarded FlexRay frame, else None"""
  if (address >> 19) != 1:
    return None
  return (address >> 17) & 0x3, (address >> 6) & 0x7FF, address & 0x3F


def heartbeat_ok(data: bytes) -> bool:
  crc = 0xFF
  for byte in data[:7]:
    crc ^= byte
    for _ in range(8):
      crc = ((crc << 1) ^ 0x1D) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
  return len(data) == 8 and (crc ^ 0xFF) == data[7]


class Link:
  def __init__(self, panda, parked_check):
    self.panda = panda
    self.parked_check = parked_check
    self.seq = 0
    self.host_counter = 0
    self.next_host_heartbeat = 0.
    self.next_panda_heartbeat = 0.
    self.box_flags = None
    self.box_seen = 0.

  def send(self, address: int, data: bytes) -> None:
    self.panda.can_send(address, data, BOX_BUS, fd=True)

  def poll(self) -> list[tuple[int, bytes]]:
    now = time.monotonic()
    if now >= self.next_panda_heartbeat:
      self.panda.send_heartbeat(engaged=False)
      self.next_panda_heartbeat = now + 0.2
    if now >= self.next_host_heartbeat:
      self.host_counter = (self.host_counter + 1) & 0xFF
      self.send(CANID_HOST_HEARTBEAT, bytes([self.host_counter]).ljust(12, b"\x00"))
      self.next_host_heartbeat = now + 0.1
    frames = []
    for address, data, bus in self.panda.can_recv():
      data = bytes(data)
      if bus == 0:
        self.parked_check.update(address, data)
      elif bus == BOX_BUS:
        if address == CANID_HEARTBEAT and heartbeat_ok(data):
          self.box_flags = data[5]
          self.box_seen = now
        frames.append((address, data))
    return frames

  def command(self, cmd: int, args: bytes = b"", timeout: float = 0.5, collect=None) -> bytes:
    self.seq = (self.seq + 1) & 0xFF
    self.send(CANID_CMD, bytes([PROTO_VERSION, cmd, self.seq, len(args)]) + args + bytes(64 - 4 - len(args)))
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
      for address, data in self.poll():
        if collect is not None:
          collect(address, data)
        if address == CANID_CMD_ACK and data[0] == cmd and data[1] == self.seq:
          if data[2] != 0:
            raise RuntimeError(f"box refused command {cmd:#x}: status {data[2]}, reply {data[3:6].hex()}")
          return data[3:]
    raise RuntimeError(f"no answer from the box to command {cmd:#x}")


class ParkedCheck:
  """Gear and speed from the car's main CAN (bus 0)"""
  def __init__(self):
    from opendbc.can.parser import CANParser
    self.parser = CANParser("volvo_mid_1", [("SPEED", 0), ("GEAR_POSITION", 0)], 0)
    self.seen = set()

  def update(self, address: int, data: bytes) -> None:
    self.parser.update([(time.monotonic_ns(), [(address, data, 0)])])
    for name in ("SPEED", "GEAR_POSITION"):
      if len(next(iter(self.parser.vl_all[name].values()), [])) > 0:
        self.seen.add(name)

  def problem(self) -> str | None:
    if self.seen != {"SPEED", "GEAR_POSITION"}:
      return "no gear or speed from the car yet"
    if self.parser.vl["GEAR_POSITION"]["GEAR_POSITION"] != 0:
      return "the car is not in P"
    if self.parser.vl["SPEED"]["SPEED"] * 0.003977 > 0.1:
      return "the car is moving"
    return None


def main() -> int:
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  parser.add_argument("--check-only", action="store_true", help="do all the checks, replace nothing")
  parser.add_argument("--offsets", help="comma-separated tilt offsets instead of the default steps, e.g. 200,400,800")
  parser.add_argument("--seconds", type=float, default=20., help="seconds per step with --offsets")
  args = parser.parse_args()
  steps = make_steps([int(o) for o in args.offsets.split(",")], args.seconds) if args.offsets else STEPS

  if subprocess.run(["pgrep", "-f", "pandad"], capture_output=True).returncode == 0:
    print("openpilot is running. Stop it first (it owns the panda), then run this again.")
    return 1

  from opendbc.car.structs import CarParams
  from panda import Panda

  panda = Panda()
  panda.set_safety_mode(CarParams.SafetyModel.allOutput, 1)  # 1: passthrough, the car's CAN is forwarded as usual
  panda.set_power_save(False)
  panda.set_obd(True)  # the box's link is on the OBD pins
  panda.set_can_data_speed_kbps(BOX_BUS, 2000)
  panda.can_clear(0xFFFF)
  link = Link(panda, ParkedCheck())
  configured = False
  try:
    deadline = time.monotonic() + 3.
    while time.monotonic() < deadline and (link.box_flags is None or link.parked_check.problem() is not None):
      link.poll()
    if link.box_flags is None:
      print("No heartbeat from the FlexRay box.")
      return 1
    if not link.box_flags & HB_FLAG_MITM:
      print(f"The box is in bypass (flags {link.box_flags:#04x}): it can't replace frames.")
      return 1
    if (problem := link.parked_check.problem()) is not None:
      print(f"Not starting: {problem}.")
      return 1
    print(f"Box OK (flags {link.box_flags:#04x}), car in P and stopped.")

    inventory: dict[int, dict[int, tuple[int, int, int]]] = {}
    for source in (0, 1, 3):
      start = 0
      while True:
        pages = []
        reply = link.command(CMD_GET_INVENTORY, struct.pack("<BH", source, start), timeout=1.,
                             collect=lambda a, d, pages=pages: pages.append(d) if a == CANID_INVENTORY else None)
        for page in pages:
          inventory.setdefault(page[0], {}).update(parse_inventory(page))
        next_start = struct.unpack_from("<H", reply, 0)[0]
        if next_start <= start:
          break
        start = next_start
    trigger = check_schedule(inventory, TARGET)
    print(f"Schedule OK: frame {TARGET} in every cycle, trigger slot {trigger}.")

    link.command(CMD_SUBSCRIBE, bytes([SUB_MODE_REPLACE, 1]) + struct.pack("<HBB", TARGET, 0, 0))
    good = bad = 0
    end = time.monotonic() + 2.
    while time.monotonic() < end:
      for address, data in link.poll():
        fwd = forwarded(address)
        if fwd is not None and fwd[0] == SRC_ECU and fwd[1] == TARGET:
          if checksum_ok(data):
            good += 1
          else:
            bad += 1
    print(f"Genuine frames in 2 s: {good} with a good checksum, {bad} bad.")
    if good < 200 or bad > 0:
      print("Not what this expects: stopping without replacing anything.")
      return 1
    if args.check_only:
      print("All checks passed (--check-only: nothing replaced).")
      return 0

    for phase in range(PHASES):
      link.command(CMD_CHANNEL_CONFIGURE, channel_configure_args(TARGET, trigger, phase, PAYLOAD_ID_BASE + phase))
    configured = True
    link.command(CMD_INJECTOR_ENABLE, b"\x01")

    for label, offset, seconds in steps:
      print(f"\n>>> {label}  (tilt {offset:+d}, {seconds} s)")
      end = time.monotonic() + seconds
      next_report = time.monotonic() + 1.
      sent = replaced = wrong = 0
      genuine_tilt = sent_tilt = None
      while time.monotonic() < end:
        for address, data in link.poll():
          fwd = forwarded(address)
          if fwd is None or fwd[1] != TARGET:
            continue
          source, _, cycle = fwd
          if source == SRC_ECU:
            payload = build_payload(data, offset, COUNTER_STEP)
            link.send(PAYLOAD_ID_BASE + cycle % PHASES, payload)
            sent += 1
            genuine_tilt, sent_tilt = tilt(data), tilt(payload)
          elif source == SRC_INJECTED:
            replaced += 1
            if not checksum_ok(data):
              wrong += 1
        if (problem := link.parked_check.problem()) is not None:
          print(f"Stopping: {problem}.")
          return 1
        if time.monotonic() - link.box_seen > 2.5:
          print("Stopping: lost the box heartbeat.")
          return 1
        if time.monotonic() >= next_report:
          print(f"    VCU1 tilt {genuine_tilt}, sent {sent_tilt} | per second: {sent} payloads, {replaced} frames replaced"
                + (f", {wrong} with a bad checksum!" if wrong else ""))
          sent = replaced = wrong = 0
          next_report += 1.
    print("\nDone.")
    return 0
  except KeyboardInterrupt:
    print("\nStopped.")
    return 1
  finally:
    if configured:
      try:
        link.command(CMD_INJECTOR_ENABLE, b"\x00")
        link.command(CMD_CHANNEL_UNCONFIGURE, struct.pack("<H", TARGET))
        print("Box back to passing everything through.")
      except Exception as e:
        print(f"Couldn't tell the box to stop ({e}). It stops by itself 0.3 s after this exits.")
    panda.set_safety_mode(CarParams.SafetyModel.noOutput)


if __name__ == "__main__":
  sys.exit(main())
