#!/usr/bin/env python3
"""The stalk's distance dial overrides NAPFollowDistance only when it moves.

Before the fix, the parser's 0 for a not-yet-received STW_ACTN_RQ (= ACC_DIST_1)
was written on every start, and the dial's resting position overwrote the
setting at every start too, so a value picked in settings never survived a drive.
"""
import unittest
from unittest.mock import patch

from opendbc.can import CANPacker
from opendbc.car import CanData
from opendbc.car.car_helpers import interfaces
from opendbc.car.tesla.preap import carstate as preap_carstate
from opendbc.car.tesla.preap.nap_params import NAPParamKeys


class _FakeParams:
  def __init__(self):
    self.puts: list[tuple[str, int]] = []

  def put(self, key, value, *args, **kwargs):
    self.puts.append((key, value))

  def get(self, key, *args, **kwargs):
    return None

  def get_bool(self, key, *args, **kwargs):
    return False


class TestFollowDistanceDial(unittest.TestCase):
  def setUp(self):
    CarInterface = interfaces["TESLA_MODEL_S_PREAP"]
    CP = CarInterface.get_params("TESLA_MODEL_S_PREAP", {i: {} for i in range(8)}, [],
                                 alpha_long=False, is_release=False, docs=False)
    self.CI = CarInterface(CP)
    self.packer = CANPacker("tesla_preap")
    self.params = _FakeParams()
    patcher = patch.object(preap_carstate, "_nap_params", self.params)
    patcher.start()
    self.addCleanup(patcher.stop)
    self.t = 0

  def _stalk(self, dtr_dist):
    self.t += 10_000_000
    address, dat, bus = self.packer.make_can_msg("STW_ACTN_RQ", 0, {"DTR_Dist_Rq": dtr_dist})
    self.CI.update([(self.t, [CanData(address, dat, bus)])])

  def _follow_puts(self):
    return [v for k, v in self.params.puts if k == NAPParamKeys.FOLLOW_DISTANCE]

  def test_no_write_before_the_stalk_is_heard(self):
    for _ in range(5):
      self.CI.update([])
    self.assertEqual(self._follow_puts(), [])

  def test_the_resting_position_does_not_overwrite_the_setting(self):
    for _ in range(5):
      self._stalk(33)
    self.assertEqual(self._follow_puts(), [])

  def test_moving_the_dial_overrides_the_setting(self):
    self._stalk(33)
    self._stalk(133)
    self._stalk(133)
    self._stalk(0)
    self.assertEqual(self._follow_puts(), [5, 1])

  def test_a_car_without_a_dial_never_writes(self):
    for _ in range(5):
      self._stalk(255)
    self.assertEqual(self._follow_puts(), [])


if __name__ == "__main__":
  unittest.main()
