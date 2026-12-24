import unittest
from unittest import mock

import openpilot.cereal.messaging as messaging
from openpilot.common.test import OpenpilotTestCase
from opendbc.car import gen_empty_fingerprint
from opendbc.car.car_helpers import interfaces
from opendbc.car.flexray_box import RecordingStatus
from opendbc.car.structs import car
from openpilot.selfdrive.car.card import Car
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.selfdrive.selfdrived.flexray_recording import flexray_recording_alerts


class TestFlexrayRecordingAlert(unittest.TestCase):
  def setUp(self):
    self.AM = AlertManager()
    self.frame = 0

  def _step(self, alive=True, **recording):
    msg = messaging.new_message('flexrayRecording')
    msg.flexrayRecording = recording
    self.AM.add_many(self.frame, flexray_recording_alerts(msg.as_reader().flexrayRecording, alive))
    self.AM.process_alerts(self.frame, set())
    self.frame += 1
    return self.AM.current_alert.alert_text_1, self.AM.current_alert.alert_text_2

  def test_only_problems_are_shown(self):
    for state in ('off', 'starting', 'ok'):
      self.assertEqual(self._step(state=state, framesFound=90, framesRecorded=61, rate=12.4), ("", ""))

  def test_not_shown_without_messages(self):
    self.assertEqual(self._step(alive=False, state='failed'), ("", ""))

  def test_problems_stay_on_screen(self):
    for _ in range(2000):
      self.assertEqual(self._step(state='degraded', framesFound=58, framesRecorded=58, rate=9.8, lost=0.21),
                       ("Some FlexRay Messages Not Saved", "21% lost, 10 times per second"))
    for _ in range(2000):
      text = self._step(state='failed')
    self.assertEqual(text, ("FlexRay Messages Not Saved", "No FlexRay data from the box"))


class TestFlexrayRecordingMessage(OpenpilotTestCase):
  def _publish(self, name, recording=None):
    CarInterface = interfaces[name]
    CP = CarInterface.get_params(name, gen_empty_fingerprint(), [], False, False, False)
    card = Car(CarInterface(CP), CarInterface.RadarInterface(CP))
    if recording is not None:
      card.CI.CS.flexray_recording = recording
    card.pm = mock.Mock()
    for card.sm.frame in range(100):
      card.state_publish(car.CarState.new_message(), None)
    return [c.args[1].flexrayRecording for c in card.pm.send.call_args_list if c.args[0] == 'flexrayRecording']

  def test_published(self):
    msgs = self._publish('VOLVO_XC40_RECHARGE', RecordingStatus('degraded', 58, 57, 9.75, 0.25))
    self.assertEqual(len(msgs), 2)
    self.assertEqual(msgs[0].to_dict(), {'state': 'degraded', 'framesFound': 58, 'framesRecorded': 57, 'rate': 9.75, 'lost': 0.25})

  def test_not_published_without_recording(self):
    self.assertEqual(self._publish('VOLVO_XC40_RECHARGE'), [])
    self.assertEqual(self._publish('TOYOTA_COROLLA_TSS2'), [])


if __name__ == "__main__":
  unittest.main()
