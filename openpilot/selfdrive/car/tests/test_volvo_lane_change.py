import unittest

from openpilot.cereal import log
from opendbc.can import CANPacker
from opendbc.car import flexray_box as fb
from opendbc.car import gen_empty_fingerprint
from opendbc.car.car_helpers import interfaces
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper


class TestVolvoLaneChange(unittest.TestCase):
  def _desire(self, blinker, push, setting=True):
    """blinker and push: 1 = left, -1 = right"""
    fingerprint = gen_empty_fingerprint()
    fingerprint[1][fb.CANID_HEARTBEAT] = fb.HEARTBEAT_LEN
    CarInterface = interfaces['POLESTAR_2']
    CP = CarInterface.get_params('POLESTAR_2', fingerprint, [], False, False, False)
    CP.alternativeExperience = 256 if setting else 0
    CI, DH = CarInterface(CP), DesireHelper()
    mid, flexray = CANPacker('volvo_mid_1'), CANPacker('volvo_flexray')
    for i in range(200):
      on = i > 50
      addr, dat, bus = flexray.make_can_msg('SWM', 1, {'LEFT_SIGNAL_ACTIVE': on and blinker > 0, 'RIGHT_SIGNAL_ACTIVE': on and blinker < 0})
      CS = CI.update([(1 + i * 10_000_000, [
        mid.make_can_msg('SPEED', 0, {'SPEED': 6000}),
        mid.make_can_msg('DRIVER_INPUT', 2, {'STEERING_DRIVER_INPUT': 8 * push if i > 100 else 0}),
        (fb.CANID_HEARTBEAT, fb.build_heartbeat(i), bus),
        (fb.forward_id(fb.SRC_VEHICLE, addr, 4), dat, bus),
      ])])
      if i % 5 == 0:
        DH.update(CS, True, 1.0)
    return DH.desire

  def test_starts_on_a_push_to_the_blinkers_side(self):
    self.assertEqual(self._desire(blinker=1, push=1), log.Desire.laneChangeLeft)
    self.assertEqual(self._desire(blinker=-1, push=-1), log.Desire.laneChangeRight)

  def test_not_without_blinker_or_push_or_setting(self):
    for args in ((1, 0), (1, -1), (-1, 1), (0, 1), (1, 1, False), (-1, -1, False)):
      self.assertEqual(self._desire(*args), log.Desire.none, args)


if __name__ == "__main__":
  unittest.main()
