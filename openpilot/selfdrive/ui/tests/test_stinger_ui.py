import json
import unittest
from importlib.resources import files
from types import SimpleNamespace
from unittest.mock import patch

from openpilot.cereal import log
from openpilot.selfdrive.ui.lib.localization import offroad_alert_text, onroad_alert_text, version_description
from openpilot.system.ui.lib.multilang import multilang


class TestStingerBlindSpots(unittest.TestCase):
  def test_lane_recovery_does_not_replay_hidden_warning(self):
    from openpilot.selfdrive.ui.onroad import model_renderer

    with patch.object(model_renderer.ui_state, "add_offroad_transition_callback"):
      renderer = model_renderer.ModelRenderer()
    draw = self.enterContext(patch.object(renderer, "_draw_blind_spot_ribbon"))
    cs = SimpleNamespace(leftBlinker=False, rightBlinker=False, leftBlindspot=False, rightBlindspot=True)
    renderer._lane_line_probs[2] = 0.9
    for confidence, detected, expected in ((0.1, True, [1]), (0.9, False, [1]), (0.9, True, [-1, 1])):
      renderer._lane_line_probs[1] = confidence
      cs.leftBlindspot = detected
      draw.reset_mock()
      renderer._draw_blind_spots(cs)
      self.assertEqual([call.args[1] for call in draw.call_args_list], expected)


class TestStingerRoadWarnings(unittest.TestCase):
  def test_korean_label_below_each_sign(self):
    from openpilot.selfdrive.ui.onroad import hud_renderer

    with patch.object(hud_renderer.gui_app, "font"):
      renderer = hud_renderer.HudRenderer()
    frame = hud_renderer.rl.Rectangle(330, 30, 1800, 1020)
    for school, label in ((False, "과속방지턱"), (True, "어린이 보호구역")):
      renderer.nav_school_zone, renderer.nav_speed_bump = school, not school
      with patch.object(hud_renderer, "rl") as draw, patch.object(renderer, "_draw_toast") as toast:
        renderer._draw_road_warning(frame, 540)
      edge = draw.draw_triangle_fan.call_args_list[0].args[0]
      toast.assert_called_once_with(frame, max(y for _, y in edge), label, hud_renderer.COLORS.WHITE, 60)

  def test_sign_tracks_current_sample_independently_of_camera_and_longitudinal_control(self):
    from opendbc.car.structs import car
    from openpilot.selfdrive.ui.onroad import hud_renderer

    state = self.enterContext(patch.object(hud_renderer, "ui_state"))
    state.CP.carFingerprint = hud_renderer.HYUNDAI.KIA_STINGER
    state.CP.openpilotLongitudinalControl = False
    state.received_since_started.side_effect = lambda service: service == "carState"
    state.sm.all_checks.return_value = False
    with patch.object(hud_renderer.gui_app, "font"):
      renderer = hud_renderer.HudRenderer()
    for zone, camera, valid in ((0, True, True), (8, False, True), (2, False, True), (0, False, True),
                                (8, True, True), (2, True, True), (2, True, False), (8, True, False)):
      cs = car.CarState.new_message(canValid=valid, cruiseState={"navSpeedBump": zone == 8, "navSchoolZone": zone == 2, "navCamera": camera})
      state.sm.__getitem__.return_value = cs
      state.stinger_car_state = cs if valid else None
      renderer._update_state()
      self.assertEqual(renderer.nav_speed_bump, zone == 8 and valid)
      self.assertEqual(renderer.nav_school_zone, zone == 2 and valid)
      self.assertEqual(renderer.nav_camera, camera and valid)


class TestStingerKoreanUI(unittest.TestCase):
  def setUp(self):
    self.enterContext(patch.dict(vars(multilang)))
    multilang._language = "ko"
    multilang.setup()
    path = files("openpilot.selfdrive.selfdrived").joinpath("alerts_offroad.json")
    self.alerts = json.loads(path.read_text(encoding="utf-8"))

  def test_personality_message(self):
    for name, label in (("Aggressive", "공격적"), ("Standard", "표준"), ("Relaxed", "편안한")):
      self.assertEqual(onroad_alert_text(f"Driving Personality: {name}"), f"주행 성향 · {label}")

  def test_speeds_and_progress(self):
    for speed in ("30 km/h", "25 mph"):
      for message in (f"Drive Above {speed}", f"Drive above {speed} to engage", f"Steer Assist Unavailable Below {speed}"):
        self.assertIn(speed, onroad_alert_text(message))
        self.assertRegex(onroad_alert_text(message), "[가-힣]")
    self.assertEqual(onroad_alert_text("Calibrating: 0%"), "보정 중 · 0%")
    self.assertEqual(onroad_alert_text("Recalibrating: 97%"), "다시 보정 중 · 97%")
    self.assertEqual(onroad_alert_text("1 minute Left"), "1분 남음")
    self.assertEqual(onroad_alert_text("12 minutes Left"), "12분 남음")

  def test_diagnostics_keep_values(self):
    for text, values in (
      ("Speed Error: -0.5 m/s", ("-0.5 m/s",)),
      ("Speed Error: nan m/s", ("nan m/s",)),
      ("Remount Device (Pitch: -2.3°, Yaw: 4.0°)", ("-2.3°", "4.0°")),
      ("Angle offset too high (Offset: -3.0°)", ("-3.0°",)),
      ("Steering rack geometry may be off (Ratio: 14.0)", ("14.0",)),
      ("Check tires, pressure, or alignment (Factor: 1.1)", ("1.1",)),
      ("Gas: -4%, Steer: 25%", ("-4%", "25%")),
      ("88% full", ("88%",)), ("57% used", ("57%",)), ("5.0% frames dropped", ("5.0%",)),
    ):
      result = onroad_alert_text(text)
      self.assertRegex(result, "[가-힣]")
      for value in values:
        self.assertIn(value, result)
    self.assertEqual(onroad_alert_text("narrowRoadCamera, cabinCamera"), "전방 카메라, 실내 카메라")
    for text in ("", "controlsd, carState", "Drive Above ???", "Driver status: 0x20", "좌측 황색선 감지"):
      self.assertEqual(onroad_alert_text(text), text)

  def test_offroad_templates(self):
    for key, alert in self.alerts.items():
      with self.subTest(key=key):
        result = offroad_alert_text(dict(alert, extra="81 °C"))
        if alert["text"] != "%1":
          self.assertRegex(result, "[가-힣]")
        if "%1" in alert["text"]:
          self.assertIn("81 °C", result)
    for key, extra, expected in (
      ("Offroad_ConnectivityNeededPrompt", "1 hour", "1시간"),
      ("Offroad_ConnectivityNeededPrompt", "12 hours", "12시간"),
      ("Offroad_ExcessiveActuation", "lateral", "조향"),
      ("Offroad_ExcessiveActuation", "longitudinal", "가감속"),
      ("Offroad_ChestnutPcieUnavailable", "Chestnut power lost. Check the 12V connection, then restart the car.", "12V 연결"),
    ):
      self.assertIn(expected, offroad_alert_text(dict(self.alerts[key], extra=extra)))

  def test_live_language_switch(self):
    description = "1.0 / stinger-scc-dev4 / 360f1d0 / Dec 31"
    self.assertEqual(version_description(description), "1.0 / stinger-scc-dev4 / 360f1d0 / 12월 31일")
    message = "Driving Personality: Standard"
    self.assertEqual(onroad_alert_text(message), "주행 성향 · 표준")
    multilang._language = "en"
    multilang.setup()
    self.assertEqual(onroad_alert_text(message), message)
    self.assertEqual(version_description(description), description)
    self.assertEqual(offroad_alert_text({"text": "%1", "extra": "3 hours"}), "3 hours")

  def test_hangul_font_after_language_switch(self):
    from openpilot.system.ui.lib import application, text_measure

    app = application.gui_app
    self.enterContext(patch.object(app, "_fallback_fonts", {}))
    self.enterContext(patch.object(app, "_hangul_pages", {}))
    self.enterContext(patch.object(app, "_hangul_menu_chars", set()))
    self.enterContext(patch.object(app, "_font_chars", set()))
    self.enterContext(patch.object(app, "big_ui", return_value=True))
    loader = self.enterContext(patch.object(app, "_load_fallback_font", side_effect=lambda name, points, size=48: (name, size)))
    self.addCleanup(text_measure.clear_text_caches)
    self.enterContext(patch.object(application.rl, "measure_text_ex", return_value=SimpleNamespace(x=30, y=48)))
    for language in ("en", "ko"):
      multilang._language = language
      multilang.setup()
      runs, _ = text_measure.layout_korean_text("symbols", "주행 SCC 후측방", 48, 0)
      self.assertEqual([run[0] for run in runs], [("KoPubWorldDotumMedium.ttf", 96), "symbols", ("KoPubWorldDotumMedium.ttf", 96)])
    loader.assert_called_once()
    self.assertIn(ord("측"), loader.call_args.args[1])
    self.assertEqual(app.hangul_font("힣"), ("KoPubWorldDotumMedium.ttf", 48))

  def test_startup_and_critical_alerts(self):
    from openpilot.selfdrive.selfdrived.events import ET, EventName, Events
    from openpilot.selfdrive.ui.onroad import alert_renderer as renderer

    events = Events()
    events.add(EventName.startupMaster)
    self.assertTrue(events.has(EventName.startupMaster))
    self.assertEqual(events.create_alerts([ET.PERMANENT]), [])
    for event in (EventName.startup, EventName.startupNoCar, EventName.startupNoControl, EventName.startupNoSecOcKey):
      events.clear()
      events.add(event)
      self.assertTrue(events.create_alerts([ET.PERMANENT]))

    ss = log.SelfdriveState.new_message(enabled=True, alertSize="full", alertStatus="critical", alertType="fcw/permanent",
                                        alertText1="BRAKE!", alertText2="Risk of Collision")
    state = SimpleNamespace(started_time=0, received_since_started=lambda _: True)
    self.enterContext(patch.object(renderer, "ui_state", state))
    self.enterContext(patch.object(renderer, "COMMA_HARDWARE", True))
    self.enterContext(patch.object(renderer.time, "monotonic", return_value=20))

    class Messages(dict):
      updated = {"selfdriveState": True}
      recv_time = {"selfdriveState": 14}

    messages = Messages(selfdriveState=ss)
    alert = renderer.get_alert(messages)
    self.assertEqual((alert.text1, alert.text2), ("브레이크를 밟으세요!", "충돌 위험"))
    self.assertEqual((alert.status, alert.size), (renderer.AlertStatus.critical, renderer.AlertSize.full))
    messages.updated["selfdriveState"] = False
    self.assertEqual(renderer.get_alert(messages).text2, "시스템 응답 없음")
