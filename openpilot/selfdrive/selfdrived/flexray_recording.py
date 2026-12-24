from openpilot.selfdrive.selfdrived.events import Alert, ET, NormalPermanentAlert


def flexray_recording_alerts(recording, alive: bool) -> list[Alert]:
  """Shows when FlexRay messages don't get into the log. Not an onroad event: the log has no event IDs reserved for forks"""
  if alive and recording.state == 'failed':
    alert = NormalPermanentAlert("FlexRay Messages Not Saved", "No FlexRay data from the box")
  elif alive and recording.state == 'degraded':
    alert = NormalPermanentAlert("Some FlexRay Messages Not Saved", f"{recording.lost * 100:.0f}% lost, {recording.rate:.0f} times per second")
  else:
    return []
  alert.alert_type = f"flexrayRecording/{ET.PERMANENT}"
  alert.event_type = ET.PERMANENT
  return [alert]
