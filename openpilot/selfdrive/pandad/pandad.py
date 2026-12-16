#!/usr/bin/env python3
# simple pandad wrapper that updates the pandas first
#
# Multi-panda: the internal panda (SPI) is always first, so it gets buses 0-2. Extra pandas on USB follow,
# e.g. a pico-flexray on buses 4-6. Every panda is addressed by its serial: Panda(None) tries USB first,
# so it would pick a USB panda over the internal one.
import os
import signal
import subprocess

from panda import Panda, PandaDFU
from openpilot.common.basedir import BASEDIR
from openpilot.common.params import Params
from openpilot.common.hardware import HARDWARE
from openpilot.common.swaglog import cloudlog


def internal_serial() -> str | None:
  serials = Panda.spi_list()
  return serials[0] if serials else None


def panda_ready() -> bool:
  """Is the internal panda up and running the firmware we ship?"""
  try:
    # a healthy panda answers on SPI within ~200ms of reset
    serial = internal_serial()
    if serial is None or not Panda.wait_for_panda(serial, timeout=1):
      cloudlog.warning("no panda found")
      return False
    with Panda(serial, cli=False) as p:
      if p.bootstub:
        cloudlog.warning(f"panda stuck in bootstub, version {p.get_version()}")
        return False
      if not p.up_to_date():
        cloudlog.warning(f"panda firmware out of date, version {p.get_version()}")
        return False
      return True
  except Exception:
    # e.g. SPI protocol mismatch with old firmware
    cloudlog.exception("pandad.panda_check_failed")
    return False


def flash_panda() -> None:
  """Reflash the internal panda's bootstub + app from the ST bootloader. Works from any state the panda can be in."""
  cloudlog.warning("flashing panda")
  HARDWARE.recover_internal_panda()
  assert Panda.wait_for_dfu(None, timeout=5), "panda didn't enter DFU"
  dfu_serials = PandaDFU.spi_list()
  assert len(dfu_serials), "internal panda isn't in DFU"
  with PandaDFU(dfu_serials[0]) as dfu:
    dfu.recover()

  serial = None
  if Panda.wait_for_panda(None, timeout=5):
    serial = internal_serial()
  assert serial is not None, "panda didn't boot into bootstub"
  with Panda(serial, cli=False) as p:
    p.flash()
  cloudlog.warning("done flashing panda")


def is_emulated(p: Panda) -> bool:
  """A panda-compatible device that isn't a panda, like a pico-flexray: it has no firmware signature."""
  return not any(p.get_signature())


def setup_usb_pandas(internal: str | None) -> list[str]:
  """Flash the real USB pandas that are out of date. Returns the USB serials, in bus order."""
  pandas = []
  for serial in Panda.usb_list():
    if serial == internal:
      continue
    with Panda(serial, cli=False) as p:
      if is_emulated(p):
        cloudlog.info(f"panda-compatible device {serial}, type {p.get_type()}: not flashing")
      elif p.bootstub or not p.up_to_date():
        cloudlog.warning(f"flashing USB panda {serial}, version {p.get_version()}")
        p.flash()
      pandas.append((p.get_type(), serial))

  # sort by hardware type, then serial, for a deterministic order
  return [serial for _, serial in sorted(pandas)]


def main() -> None:
  # signal pandad to close the relay and exit
  def signal_handler(signum, frame):
    cloudlog.info(f"Caught signal {signum}, exiting")
    nonlocal do_exit
    do_exit = True
    if process is not None:
      process.send_signal(signal.SIGINT)

  process = None
  do_exit = False
  signal.signal(signal.SIGINT, signal_handler)

  # check health for lost heartbeat. Only the internal panda: a pico-flexray has no v1.0 health packet
  try:
    if (serial := internal_serial()) is not None:
      with Panda(serial) as p:
        health = p.health()
        if p.is_internal() and health["heartbeat_lost"]:
          Params().put_bool("PandaHeartbeatLost", True, block=True)
          cloudlog.event("heartbeat lost", deviceState=health)
  except Exception:
    cloudlog.exception("pandad.uncaught_exception")

  count = 0
  while not do_exit:
    try:
      cloudlog.event("pandad.flash_and_connect", count=count)
      count += 1

      HARDWARE.reset_internal_panda()
      if not panda_ready():
        flash_panda()
        assert panda_ready(), "panda not ready after flashing"

      internal = internal_serial()
      assert internal is not None, "internal panda disappeared"
      panda_serials = [internal, *setup_usb_pandas(internal)]
      cloudlog.info(f"{len(panda_serials)} panda(s), in bus order: {panda_serials}")

      # run real pandad
      os.environ['MANAGER_DAEMON'] = 'pandad'
      process = subprocess.Popen(["./pandad", *panda_serials], cwd=os.path.join(BASEDIR, "openpilot/selfdrive/pandad"))
      process.wait()
    except Exception:
      cloudlog.exception("pandad.uncaught_exception")


if __name__ == "__main__":
  main()
