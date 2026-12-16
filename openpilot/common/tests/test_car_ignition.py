import unittest
from unittest import mock

from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.common import car_ignition
from openpilot.common.car_ignition import CarIgnition

PandaType = log.PandaState.PandaType


class FakeParams:
  def __init__(self, brand: str | None):
    self.set_brand(brand)

  def set_brand(self, brand: str | None):
    self.cp = None if brand is None else car.CarParams.new_message(brand=brand).to_bytes()

  def get(self, key):
    assert key == "CarParamsPersistent"
    return self.cp


def panda(line: bool, can: bool, panda_type=PandaType.tres):
  return log.PandaState.new_message(ignitionLine=line, ignitionCan=can, pandaType=panda_type)


# (line, can) -> stock ignition, CAN-only ignition
CASES = {(False, False): (False, False), (True, False): (True, False), (False, True): (True, True), (True, True): (True, True)}


class TestCarIgnition(unittest.TestCase):
  def _check(self, brand, can_only):
    ign = CarIgnition(FakeParams(brand))
    for (line, can), (stock, can_ign) in CASES.items():
      with self.subTest(brand=brand, line=line, can=can):
        self.assertEqual(can_ign if can_only else stock, ign.ignition([panda(line, can)]))

  def test_no_car_yet_is_stock(self):
    # before the first fingerprint, the line still starts onroad
    self._check(None, can_only=False)

  def test_volvo_is_can_only(self):
    # a Volvo woken by a diagnostic interface: line high, CAN ignition off -> not onroad
    self._check("volvo", can_only=True)

  def test_other_brands_are_stock(self):
    for brand in ("toyota", "hyundai", "tesla", "rivian", "mock"):
      self._check(brand, can_only=False)

  def test_any_panda_and_unknown_pandas_ignored(self):
    for brand in (None, "volvo"):
      ign = CarIgnition(FakeParams(brand))
      self.assertTrue(ign.ignition([panda(False, False), panda(True, True)]))
      self.assertFalse(ign.ignition([panda(True, True, PandaType.unknown)]))
      self.assertFalse(ign.ignition([]))

  def test_brand_refreshes(self):
    params = FakeParams("toyota")
    ign = CarIgnition(params)
    line_only = [panda(True, False)]
    with mock.patch.object(car_ignition.time, "monotonic", return_value=1000.0):
      self.assertTrue(ign.ignition(line_only))
      params.set_brand("volvo")
      self.assertTrue(ign.ignition(line_only))  # not re-read before BRAND_REFRESH_S
    with mock.patch.object(car_ignition.time, "monotonic", return_value=1000.0 + car_ignition.BRAND_REFRESH_S):
      self.assertFalse(ign.ignition(line_only))


if __name__ == "__main__":
  unittest.main()
