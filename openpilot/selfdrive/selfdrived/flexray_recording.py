from openpilot.selfdrive.selfdrived.events import Alert, ET, NormalPermanentAlert

SLOW_LINK_DURATION = 8.  # s


class FlexrayRecordingAlerts:
  """Shows when FlexRay messages don't get into the log. Not onroad events: the log has no event IDs reserved for forks"""
  def __init__(self):
    self.slow_link_shown = False

  def update(self, recording, alive: bool) -> list[Alert]:
    if not alive:
      return []
    if recording.state == 'failed':
      alert = NormalPermanentAlert("FlexRay Messages Not Saved", "No FlexRay data from the box")
    elif recording.state == 'degraded':
      alert = NormalPermanentAlert("Some FlexRay Messages Not Saved", f"{recording.lost * 100:.0f}% lost, {recording.rate:.0f} times per second")
    elif recording.slowLink and not self.slow_link_shown:
      # only information, driving isn't affected: once per drive
      self.slow_link_shown = True
      alert = NormalPermanentAlert("FlexRay Box on the Slow Link", "Less data is recorded, driving isn't affected", duration=SLOW_LINK_DURATION)
      alert.alert_type = f"flexraySlowLink/{ET.PERMANENT}"
      alert.event_type = ET.PERMANENT
      return [alert]
    else:
      return []
    alert.alert_type = f"flexrayRecording/{ET.PERMANENT}"
    alert.event_type = ET.PERMANENT
    return [alert]
