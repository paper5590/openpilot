import unittest
from unittest import mock

from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from opendbc.car import gen_empty_fingerprint
from opendbc.car.car_helpers import interfaces
from opendbc.car.volvo.values import VolvoFlags
from openpilot.selfdrive.car.card import Car, panda_has_fast_link


class TestVolvoSettings(OpenpilotTestCase):
  def _alternative_experience(self, name):
    CarInterface = interfaces[name]
    CP = CarInterface.get_params(name, gen_empty_fingerprint(), [], False, False, False)
    return Car(CarInterface(CP), CarInterface.RadarInterface(CP)).CP.alternativeExperience

  def test_settings_are_off_by_default_and_volvo_only(self):
    self.assertEqual(self._alternative_experience('POLESTAR_2'), 0)
    for param, flag in (("VolvoDoubleTapCruise", 64), ("VolvoSpoofPAHandsOnWheel", 128), ("VolvoFlexrayBlinkers", 256)):
      Params().put_bool(param, True, block=True)
      self.assertEqual(self._alternative_experience('POLESTAR_2'), flag)
      self.assertEqual(self._alternative_experience('TOYOTA_COROLLA_TSS2'), 0)
      Params().put_bool(param, False, block=True)

  def test_fast_flexray_link_only_with_a_panda_that_has_it(self):
    for fast in (True, False):
      with mock.patch('openpilot.selfdrive.car.card.panda_has_fast_link', return_value=fast):
        for name, expected in (('VOLVO_XC40_RECHARGE', fast), ('TOYOTA_COROLLA_TSS2', False)):
          CarInterface = interfaces[name]
          CP = CarInterface.get_params(name, gen_empty_fingerprint(), [], False, False, False)
          before = CP.flags
          flags = Car(CarInterface(CP), CarInterface.RadarInterface(CP)).CP.flags
          self.assertEqual(flags, before | (VolvoFlags.FLEXRAY_FAST_LINK if expected else 0))

  def test_panda_has_fast_link(self):
    with mock.patch('builtins.open', mock.mock_open(read_data="FDCANx->DBTP |= FDCAN_DBTP_TDC;")):
      self.assertTrue(panda_has_fast_link())
    with mock.patch('builtins.open', mock.mock_open(read_data="FDCANx->DBTP = 0;")):
      self.assertFalse(panda_has_fast_link())
    with mock.patch('builtins.open', side_effect=FileNotFoundError):  # e.g. a release without the panda source
      self.assertFalse(panda_has_fast_link())

  def test_headlight_lowering_levels(self):
    # off, +50, +75, +100, +125
    for level, flags in ((0, 0), (1, 512), (2, 512 | 1024), (3, 512 | 2048), (4, 512 | 3072), (7, 0)):
      Params().put("VolvoHeadlightLowering", level, block=True)
      self.assertEqual(self._alternative_experience('POLESTAR_2'), flags)
      self.assertEqual(self._alternative_experience('TOYOTA_COROLLA_TSS2'), 0)
    Params().put("VolvoHeadlightLowering", 0, block=True)

if __name__ == "__main__":
  unittest.main()
