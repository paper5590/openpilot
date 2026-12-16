"""The car's ignition from pandaStates, the one rule for hardwared (onroad), manager and the UI.

Stock openpilot takes ignition from the harness ignition line OR the panda's CAN ignition. On some
cars the line is high with the car off, e.g. a Volvo woken by a diagnostic interface, while the
panda's CAN ignition reads the car's real power state. For those brands CAN ignition alone counts.
The brand is the last car openpilot fingerprinted (CarParamsPersistent); until there is one, the
stock rule applies, so a first drive still goes onroad and fingerprints.
"""
import time

from opendbc.car.structs import car
from openpilot.cereal import log, messaging
from openpilot.common.params import Params

# brands whose panda CAN ignition (opendbc/safety/ignition.h) is the car's ignition
CAN_IGNITION_ONLY_BRANDS = {"volvo"}

BRAND_REFRESH_S = 10.0


class CarIgnition:
  def __init__(self, params: Params | None = None):
    self.params = params or Params()
    self.can_only = False
    self._cp_bytes: bytes | None = None
    self._last_refresh = -BRAND_REFRESH_S

  def _refresh_brand(self) -> None:
    now = time.monotonic()
    if now - self._last_refresh < BRAND_REFRESH_S:
      return
    self._last_refresh = now

    cp_bytes = self.params.get("CarParamsPersistent")
    if cp_bytes != self._cp_bytes:
      self._cp_bytes = cp_bytes
      brand = messaging.log_from_bytes(cp_bytes, car.CarParams).brand if cp_bytes else ""
      self.can_only = brand in CAN_IGNITION_ONLY_BRANDS

  def ignition(self, panda_states) -> bool:
    """The car's ignition: any panda's, from the sources that count for this car"""
    self._refresh_brand()
    pandas = [ps for ps in panda_states if ps.pandaType != log.PandaState.PandaType.unknown]
    if self.can_only:
      return any(ps.ignitionCan for ps in pandas)
    return any(ps.ignitionLine or ps.ignitionCan for ps in pandas)
