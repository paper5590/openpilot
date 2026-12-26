import os
import struct
import sys

import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import volvo_headlight_tilt as vht

# genuine frame 59 from VCU1, first 8 bytes, from a drive: counters 0 to 5
GENUINE = [bytes.fromhex(h) for h in ("000047d707a90000", "0000474a17a90000", "000047f027a90000",
                                      "0000476d37a90000", "000047d547a80000", "0000470457a90000")]

ALL = 2**64 - 1


def with_checksum(frame) -> bytes:
  frame = bytearray(frame)
  frame[3] = vht.crc8_1d((frame[5], frame[4])) ^ vht.CRC_XOR[frame[4] >> 4]
  return bytes(frame)


class TestVolvoHeadlightTilt(unittest.TestCase):
  def test_checksum_of_genuine_frames(self):
    for frame in GENUINE:
      assert vht.checksum_ok(frame)


  def test_checksum_catches_a_changed_tilt(self):
    frame = bytearray(GENUINE[0])
    frame[5] ^= 0x01
    assert not vht.checksum_ok(bytes(frame))


  def test_tilt(self):
    assert vht.tilt(GENUINE[0]) == 0x7A9
    assert vht.tilt(GENUINE[4]) == 0x7A8


  def test_payload_changes_tilt_and_counter_only(self):
    out = vht.build_payload(GENUINE[0], offset=150, counter_step=2)
    assert len(out) == 8
    assert vht.tilt(out) == 0x7A9 + 150
    assert vht.counter(out) == 2
    assert vht.checksum_ok(out)
    assert out[:3] == GENUINE[0][:3] and out[6:] == GENUINE[0][6:]


  def test_payload_counter_wraps_at_15(self):
    out = vht.build_payload(with_checksum(bytes.fromhex("000047ffe7a90000")), offset=0, counter_step=2)
    assert vht.counter(out) == 1  # 14 + 2, the counter counts 0 to 14


  def test_payload_tilt_stays_in_range(self):
    low = bytearray(GENUINE[0])
    low[4] &= 0xF0
    low[5] = 10
    assert vht.tilt(vht.build_payload(with_checksum(low), offset=-300, counter_step=2)) == 0
    assert vht.tilt(vht.build_payload(GENUINE[0], offset=4000, counter_step=2)) == 4095


  def test_payload_refuses_a_frame_with_a_bad_checksum(self):
    frame = bytearray(GENUINE[0])
    frame[3] ^= 0xFF
    with self.assertRaises(ValueError):
      vht.build_payload(bytes(frame), offset=0, counter_step=2)


  def test_channel_configure_args(self):
    args = vht.channel_configure_args(target=59, trigger=58, phase=2, payload_id=0x702)
    assert args[:2] == bytes([0x30, 14])
    assert struct.unpack("<HHBBBBBBBBH", args[2:]) == (59, 58, 0x08, 1, 0x3, 2, 0, 0, 0, 0, 0x702)


  def test_parse_inventory_keeps_null_cycles(self):
    data = bytes([1, 0, 2]) + struct.pack("<HBBQQ", 58, 4, 0, 0x0F, 0xF0) + struct.pack("<HBBQQ", 59, 16, 0, 2**64 - 1, 0)
    assert vht.parse_inventory(data) == {58: (8, 0x0F, 0xF0), 59: (32, 2**64 - 1, 0)}



  def test_trigger_is_the_slot_before_when_it_is_in_every_target_cycle(self):
    inventory = {0: {58: (8, 0x5555555555555555, 0)}, 1: {58: (8, 0xAAAAAAAAAAAAAAAA, 0), 59: (32, ALL, 0)}}
    assert vht.check_schedule(inventory, target=59) == 58


  def test_trigger_counts_null_frames(self):
    inventory = {1: {58: (8, 0x00000000FFFFFFFF, 0xFFFFFFFF00000000), 59: (32, ALL, 0)}}
    assert vht.check_schedule(inventory, target=59) == 58


  def test_schedule_refuses_a_missing_trigger_cycle(self):
    inventory = {1: {58: (8, ALL & ~1, 0), 59: (32, ALL, 0)}}
    with self.assertRaises(ValueError):
      vht.check_schedule(inventory, target=59)


  def test_schedule_refuses_a_target_not_in_every_cycle(self):
    inventory = {1: {58: (8, ALL, 0), 59: (32, 0x5555555555555555, 0)}}
    with self.assertRaises(ValueError):
      vht.check_schedule(inventory, target=59)


  def test_custom_steps_alternate_with_no_change(self):
    self.assertEqual(vht.make_steps([200, 400], 20), [("no change", 0, 20), ("tilt +200", 200, 20), ("no change", 0, 20),
                                                      ("tilt +400", 400, 20), ("no change", 0, 20)])

  def test_custom_steps_refuse_too_big(self):
    with self.assertRaises(ValueError):
      vht.make_steps([vht.MAX_OFFSET + 1], 20)

  def test_steps_stay_small_and_end_on_no_change(self):
    assert all(abs(offset) <= vht.MAX_OFFSET for _, offset, _ in vht.STEPS)
    assert vht.STEPS[0][1] == 0 and vht.STEPS[-1][1] == 0


if __name__ == "__main__":
  unittest.main()
