from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.selfdrived.events import Alert, ET, NormalPermanentAlert

OK_FRAMES = int(10. / DT_CTRL)


class FlexrayRecordingAlert:
  """Shows how recording from the FlexRay box goes. Not an onroad event: the log has no event IDs reserved for forks"""
  def __init__(self):
    self.ok_frames = 0

  def update(self, recording, alive: bool) -> list[Alert]:
    # problems stay on screen, that it works is only shown at first
    if not alive:
      return []
    if recording.state == 'failed':
      alert = NormalPermanentAlert("FlexRay Not Recording", "No FlexRay data from the box")
    elif recording.state == 'degraded':
      alert = NormalPermanentAlert("FlexRay Recording Incomplete", f"{recording.lost * 100:.0f}% lost, {recording.rate:.0f} times per second")
    elif recording.state == 'ok' and self.ok_frames < OK_FRAMES:
      self.ok_frames += 1
      if recording.framesRecorded < recording.framesFound:
        text = f"{recording.framesRecorded} of {recording.framesFound} messages at a time"
      else:
        text = f"{recording.framesRecorded} messages, {recording.rate:.0f} times per second"
      alert = NormalPermanentAlert("FlexRay Recording", text)
    else:
      return []
    alert.alert_type = f"flexrayRecording/{ET.PERMANENT}"
    alert.event_type = ET.PERMANENT
    return [alert]
