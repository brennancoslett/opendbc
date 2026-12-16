import math
import unittest

from opendbc.car.tesla.preap.regen_cap import LIFT_SETTLE_MS, RegenCapEstimator, regen_decel_limit


def _rpm_torque_for(kw, rpm=5000.0):
  return -kw * 1000.0 / (rpm * 2.0 * math.pi / 60.0), rpm


class TestRegenCapEstimator(unittest.TestCase):

  def _lift(self, est, kw, t0, ms, pedal=0.0, rpm=5000.0):
    torque, rpm = _rpm_torque_for(kw, rpm)
    for t in range(t0, t0 + ms, 10):
      est.update(t, pedal, torque, rpm)
    return t0 + ms

  def test_unknown_until_a_settled_lift(self):
    est = RegenCapEstimator()
    self._lift(est, 30.0, 0, LIFT_SETTLE_MS - 10)
    self.assertEqual(est.cap_kw, 0.0)
    self._lift(est, 30.0, LIFT_SETTLE_MS, 500)
    self.assertAlmostEqual(est.cap_kw, 30.0, delta=0.5)

  def test_pedal_or_low_rpm_does_not_count(self):
    est = RegenCapEstimator()
    self._lift(est, 30.0, 0, 5000, pedal=10.0)
    self._lift(est, 30.0, 5000, 5000, rpm=2000.0)
    self.assertEqual(est.cap_kw, 0.0)

  def test_tracks_a_warming_battery_and_holds_between_lifts(self):
    est = RegenCapEstimator()
    t = self._lift(est, 27.0, 0, 3000)
    self._lift(est, 0.0, t, 5000, pedal=20.0)  # driving on the pedal
    self.assertAlmostEqual(est.cap_kw, 27.0, delta=0.5)
    self._lift(est, 32.0, t + 5000, 4000)
    self.assertAlmostEqual(est.cap_kw, 32.0, delta=0.5)

  def test_garbage_is_ignored(self):
    est = RegenCapEstimator()
    self._lift(est, 30.0, 0, 3000)
    est.update(4000, 0.0, float('nan'), 5000.0)
    self.assertAlmostEqual(est.cap_kw, 30.0, delta=0.5)


class TestRegenDecelLimit(unittest.TestCase):

  def test_matches_the_measured_decel(self):
    # Drives 00000156/158/159 full lift: about -1.10 m/s^2 at 12-20 m/s on ~29 kW.
    self.assertAlmostEqual(regen_decel_limit(16.0, 29.0), -1.0, delta=0.1)

  def test_unknown_cap_or_too_slow(self):
    self.assertIsNone(regen_decel_limit(20.0, 0.0))
    self.assertIsNone(regen_decel_limit(0.5, 30.0))

  def test_weaker_at_speed(self):
    self.assertGreater(regen_decel_limit(30.0, 30.0), regen_decel_limit(15.0, 30.0))


if __name__ == "__main__":
  unittest.main()
