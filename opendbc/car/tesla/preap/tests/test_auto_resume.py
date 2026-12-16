#!/usr/bin/env python3
"""Auto resume: releasing the brake at a stop gives pedal longitudinal back.

The brake always takes longitudinal away and keeps lateral. With the NAP
setting on, letting the brake off with the car stopped re-engages at the set
speed the brake took over from; released while rolling, nothing happens.
"""
import unittest

from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.tesla.preap.engagement import PreAPEngagement

WINDOW_MS = 400
MAIN = 2
IDLE = 0


class TestAutoResume(unittest.TestCase):

  def setUp(self):
    self.eng = PreAPEngagement(double_pull_enabled=True, double_pull_window_ms=WINDOW_MS)
    self.t = 1000

  def _frame(self, v_ego, brake, buttons=IDLE, prev=IDLE, auto_resume=True, use_pedal=True):
    self.t += 10
    self.eng.process_buttons(
      cruise_buttons=buttons, prev_cruise_buttons=prev, curr_time_ms=self.t,
      v_ego=v_ego, speed_units="KPH", use_pedal=use_pedal, pedal_long_allowed=use_pedal,
      long_control_allowed=True, real_brake_pressed=brake,
      no_pedal_acc=not use_pedal, auto_resume=auto_resume)

  def _pull(self, v_ego, **kw):
    self._frame(v_ego, False, MAIN, IDLE, **kw)
    self._frame(v_ego, False, IDLE, MAIN, **kw)

  def _engage(self, kph, **kw):
    v = kph / CV.MS_TO_KPH
    self._pull(v, **kw)
    self.t += 150
    self._pull(v, **kw)
    self.assertTrue(self.eng.enableLongControl)
    self.t += WINDOW_MS + 100  # let the burst close

  def _brake_to_stop_and_release(self, release_speed=0.0, **kw):
    self._frame(10.0, True, **kw)
    self.assertFalse(self.eng.enableLongControl)
    self.assertTrue(self.eng.cruiseEnabled, "brake must keep lateral")
    for _ in range(50):
      self._frame(0.0, True, **kw)
    self.eng.longCtrlEvent = None
    self._frame(release_speed, False, **kw)

  def test_release_at_a_stop_resumes_the_set_speed(self):
    self._engage(60)
    self._brake_to_stop_and_release()
    self.assertTrue(self.eng.enableLongControl)
    self.assertAlmostEqual(self.eng.pedal_speed_kph, 60.0, places=0)
    self.assertEqual(self.eng.longCtrlEvent, "pccEnabled")

  def test_setting_off_keeps_lateral_only(self):
    self._engage(60, auto_resume=False)
    self._brake_to_stop_and_release(auto_resume=False)
    self.assertFalse(self.eng.enableLongControl)
    self.assertTrue(self.eng.cruiseEnabled)

  def test_release_while_rolling_does_not_resume(self):
    self._engage(60)
    self._brake_to_stop_and_release(release_speed=3.0)
    self.assertFalse(self.eng.enableLongControl)
    # and stays disarmed once the car later stops
    self._frame(0.0, False)
    self.assertFalse(self.eng.enableLongControl)

  def test_stalk_pull_during_the_stop_disarms(self):
    self._engage(60)
    self._frame(10.0, True)
    self._frame(0.0, True, MAIN, IDLE)
    self._frame(0.0, True, IDLE, MAIN)
    self._frame(0.0, False)
    self.assertFalse(self.eng.enableLongControl)

  def test_lateral_lost_during_the_stop_disarms(self):
    self._engage(60)
    self._frame(10.0, True)
    self.eng.handle_steering_disengage(True)
    self.eng.handle_steering_disengage(False)
    self._frame(0.0, False)
    self.assertFalse(self.eng.cruiseEnabled)
    self.assertFalse(self.eng.enableLongControl)

  def test_brake_with_no_longitudinal_does_not_arm(self):
    # Lateral only (single pull): nothing for the brake to take away.
    self._pull(10.0)
    self.t += WINDOW_MS + 100
    self._frame(0.0, True)
    self._frame(0.0, False)
    self.assertFalse(self.eng.enableLongControl)

  def test_no_pedal_mode_does_not_resume(self):
    self._engage(60, use_pedal=False)
    self._brake_to_stop_and_release(use_pedal=False)
    self.assertFalse(self.eng.enableLongControl)

  def test_resumes_once_per_brake(self):
    self._engage(60)
    self._brake_to_stop_and_release()
    self.assertTrue(self.eng.enableLongControl)
    self.eng.longCtrlEvent = None
    for _ in range(20):
      self._frame(0.0, False)
    self.assertIsNone(self.eng.longCtrlEvent)


if __name__ == "__main__":
  unittest.main()
