import unittest

from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from opendbc.car import gen_empty_fingerprint
from opendbc.car.car_helpers import interfaces
from openpilot.selfdrive.car.card import Car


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


  def test_headlight_lowering_levels(self):
    # off, low, medium, high; 1 is what "on" was when it was a toggle
    for level, flags in ((0, 0), (1, 512), (2, 512 | 1024), (3, 512 | 2048), (7, 0)):
      Params().put("VolvoHeadlightLowering", level, block=True)
      self.assertEqual(self._alternative_experience('POLESTAR_2'), flags)
      self.assertEqual(self._alternative_experience('TOYOTA_COROLLA_TSS2'), 0)
    Params().put("VolvoHeadlightLowering", 0, block=True)

if __name__ == "__main__":
  unittest.main()
