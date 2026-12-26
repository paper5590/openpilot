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
    for param, flag in (("VolvoDoubleTapCruise", 64), ("VolvoSpoofPAHandsOnWheel", 128), ("VolvoFlexrayBlinkers", 256), ("VolvoHeadlightLowering", 512)):
      Params().put_bool(param, True, block=True)
      self.assertEqual(self._alternative_experience('POLESTAR_2'), flag)
      self.assertEqual(self._alternative_experience('TOYOTA_COROLLA_TSS2'), 0)
      Params().put_bool(param, False, block=True)


if __name__ == "__main__":
  unittest.main()
