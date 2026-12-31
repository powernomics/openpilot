import threading
import unittest
from unittest.mock import patch

import numpy as np

from openpilot.common.test import OpenpilotTestCase
from openpilot.cereal import log, messaging
from openpilot.cereal.messaging import SubMaster, PubMaster
from openpilot.selfdrive.ui.soundd import (SELFDRIVE_STATE_TIMEOUT, DecelNotice, SCHOOL_ZONE, SPEED_BUMP, Soundd,
                                           check_selfdrive_timeout_alert, sound_list)

AudibleAlert = log.SelfdriveState.AudibleAlert


class TestSoundd(OpenpilotTestCase):
  def test_check_selfdrive_timeout_alert(self, mocker):
    sm = SubMaster(['selfdriveState'])
    pm = PubMaster(['selfdriveState'])

    cs = messaging.new_message('selfdriveState')
    cs.selfdriveState.enabled = True
    threading.Timer(0.01, pm.send, args=("selfdriveState", cs)).start()
    sm.update(100)
    assert sm.updated['selfdriveState']

    sm.recv_time['selfdriveState'] = 0
    clock = mocker.patch("openpilot.selfdrive.ui.soundd.time.monotonic", return_value=SELFDRIVE_STATE_TIMEOUT)
    assert not check_selfdrive_timeout_alert(sm)

    clock.return_value = SELFDRIVE_STATE_TIMEOUT + 0.1
    assert check_selfdrive_timeout_alert(sm)

    clock.return_value = SELFDRIVE_STATE_TIMEOUT + 10
    assert not check_selfdrive_timeout_alert(sm)

  # TODO: add test with micd for checking that soundd actually outputs sounds


class TestDecelSpeech(unittest.TestCase):
  def test_play_once_and_rearm(self):
    s = Soundd()
    for notice, key in ((DecelNotice.speedBump, SPEED_BUMP), (DecelNotice.schoolZone, SCHOOL_ZONE)):
      s.update_decel_notice(notice)
      data = s.loaded_sounds[key]
      self.assertGreater(np.max(np.abs(data)), 0)
      first = s.get_sound_data(4096)
      s.update_alert(AudibleAlert.none)
      s.update_decel_notice(notice)
      played = np.concatenate([first, s.get_sound_data(len(data) - len(first))])
      np.testing.assert_array_equal(played, data * s.current_volume)
      s.update_alert(AudibleAlert.none)
      s.update_decel_notice(notice)
      self.assertFalse(s.get_sound_data(4096).any())
      s.update_decel_notice(DecelNotice.none)
      s.update_decel_notice(notice)
      np.testing.assert_array_equal(first, s.get_sound_data(4096))
      s.update_decel_notice(DecelNotice.none)
      self.assertFalse(s.get_sound_data(4096).any())

  def test_zone_switch_and_system_alert_priority(self):
    s = Soundd()
    s.update_decel_notice(DecelNotice.speedBump)
    s.get_sound_data(4096)
    s.update_decel_notice(DecelNotice.schoolZone)
    self.assertEqual((s.current_sound, s.current_sound_frame), (SCHOOL_ZONE, 0))
    s.update_alert(AudibleAlert.warningImmediateSystem)
    s.update_decel_notice(DecelNotice.speedBump)
    self.assertEqual(s.current_alert, AudibleAlert.warningImmediateSystem)
    s.update_alert(AudibleAlert.none)
    s.update_decel_notice(DecelNotice.speedBump)
    self.assertEqual(s.current_alert, AudibleAlert.none)

  def test_missing_voice_keeps_system_alerts(self):
    with patch.dict(sound_list, {SPEED_BUMP: ("missing.wav", 1, 1.0)}), patch("openpilot.selfdrive.ui.soundd.cloudlog"):
      s = Soundd()
    s.update_decel_notice(DecelNotice.speedBump)
    self.assertEqual(s.current_alert, AudibleAlert.none)
    s.update_alert(AudibleAlert.warningImmediateSystem)
    self.assertTrue(s.get_sound_data(4096).any())
