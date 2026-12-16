"""Stalk timing in no-pedal mode, replayed from drive 00000156--3d23a3e6e5.

Each test is a sequence seen on that drive, reduced to the frames that matter:
  - a quick double pull, where the second pull's engage saw the first pull's
    cancel still in flight and gave up on a stale ENABLED (518.9 s, 524.0 s);
  - engage retries sent faster than the panda's 300 ms speed-button limit;
  - an engage that never lands leaving openpilot claiming longitudinal;
  - a renorm cancel undone by the driver's next pull (269.4 s);
  - the DI reading a first-detent press as 5 mph right after a second-detent
    one, which looped DN_2ND/UP_1ST for five cycles (57-62 s);
  - ±1 mph dithering while the planner was content (634-641 s).
"""
from types import SimpleNamespace
from unittest.mock import MagicMock

from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.tesla.carcontroller import CarController, DI_LOST_FRAMES
from opendbc.car.tesla.preap import no_pedal_acc as vacc
from opendbc.car.tesla.preap.engagement import PreAPEngagement
from opendbc.car.tesla.preap.no_pedal_acc import (
  NoPedalACCController, AUTO_ACTION_SPACING_MS, DECEL_REPEAT_SPACING_MS, SECOND_DETENT_SETTLE_MS,
)
from opendbc.car.tesla.preap.stock_cc_spoofer import (
  StockCCSpoofer, CANCEL_DELAY_FRAMES, CANCEL_SETTLE_FRAMES, CC_ENGAGE_TIMEOUT_FRAMES,
  ENGAGE_RETRY_FRAMES,
)
from opendbc.car.tesla.values import CruiseButtons

BUS = 0


def spoof_cs(di="STANDBY"):
  return SimpleNamespace(preap_cc_cancel_needed=False, preap_cc_engage_needed=False,
                         di_cruise_state=di, msg_stw_actn_req={"MC_STW_ACTN_RQ": 3},
                         v_cruise_actual_kph=0.0, out=SimpleNamespace(vEgo=19.0))


def sent_buttons(can):
  return [c.args[0] for c in can.create_action_request.call_args_list]


def run(spoofer, cs, can, frames, di_at=None):
  """Tick frames, switching di_cruise_state at the frames given in di_at."""
  di_at = di_at or {}
  log = []
  for f in frames:
    if f in di_at:
      cs.di_cruise_state = di_at[f]
    n = can.create_action_request.call_count
    spoofer.update(cs, f, can, BUS)
    if can.create_action_request.call_count > n:
      log.append((f, can.create_action_request.call_args.args[0]))
  return log


class TestQuickDoublePull:

  def test_engage_waits_for_its_own_cancel_to_land(self):
    """518.9 s: the second pull came 200 ms after the first, before the DI acted
    on the first pull's cancel. ENABLED at that point is stale."""
    s, can = StockCCSpoofer(), MagicMock()
    cs = spoof_cs(di="ENABLED")  # the driver's first pull engaged the DI natively
    cs.preap_cc_cancel_needed = True
    s.update(cs, 0, can, BUS)
    log = run(s, cs, can, range(1, 20))
    assert log == [(CANCEL_DELAY_FRAMES, CruiseButtons.CANCEL)]

    cs.preap_cc_engage_needed = True  # second pull, DI still reads ENABLED
    log = run(s, cs, can, range(20, 30))
    assert s.cc_engage_phase != 0, "a stale ENABLED must not end the engage"
    assert log == []

    # the cancel lands; the engage must now bring the DI back
    log = run(s, cs, can, range(30, 60), di_at={30: "STANDBY"})
    assert (30, CruiseButtons.SET_ACCEL) in log
    run(s, cs, can, range(60, 80), di_at={60: "ENABLED"})
    assert s.cc_engage_phase == 0
    assert not s.engage_failed

  def test_ignored_cancel_lets_engage_accept_enabled_after_settle(self):
    """If the DI never leaves ENABLED, the cancel was lost (or the driver's next
    pull resumed it): after the settle window, ENABLED is real."""
    s, can = StockCCSpoofer(), MagicMock()
    cs = spoof_cs(di="ENABLED")
    cs.preap_cc_cancel_needed = True
    s.update(cs, 0, can, BUS)
    run(s, cs, can, range(1, 20))
    cs.preap_cc_engage_needed = True
    run(s, cs, can, range(20, CANCEL_DELAY_FRAMES + CANCEL_SETTLE_FRAMES + 20))
    assert s.cc_engage_phase == 0
    assert CruiseButtons.SET_ACCEL not in sent_buttons(can)


class TestEngageRetries:

  def test_set_retries_respect_the_panda_rate_limit(self):
    s, can = StockCCSpoofer(), MagicMock()
    cs = spoof_cs(di="STANDBY")
    cs.preap_cc_engage_needed = True
    log = run(s, cs, can, range(CC_ENGAGE_TIMEOUT_FRAMES))
    frames = [f for f, b in log if b == CruiseButtons.SET_ACCEL]
    assert len(frames) >= 2
    assert all(b - a >= ENGAGE_RETRY_FRAMES for a, b in zip(frames, frames[1:], strict=False))

  def test_failed_engage_is_reported_once(self):
    s, can = StockCCSpoofer(), MagicMock()
    cs = spoof_cs(di="STANDBY")  # e.g. below the stock CC's minimum speed
    cs.preap_cc_engage_needed = True
    flags = []
    for f in range(CC_ENGAGE_TIMEOUT_FRAMES + 30):
      s.update(cs, f, can, BUS)
      flags.append(s.engage_failed)
    assert flags.count(True) == 1
    assert s.cc_engage_phase == 0

  def test_no_retry_lands_after_the_engage_is_declared_failed(self):
    s, can = StockCCSpoofer(), MagicMock()
    cs = spoof_cs(di="STANDBY")
    cs.preap_cc_engage_needed = True
    log = run(s, cs, can, range(CC_ENGAGE_TIMEOUT_FRAMES + 1))
    last = max(f for f, b in log if b == CruiseButtons.SET_ACCEL)
    assert CC_ENGAGE_TIMEOUT_FRAMES - last >= CANCEL_SETTLE_FRAMES


class TestRenormCancelUndone:

  def test_renorm_resends_cancel_when_the_di_never_drops(self):
    """269.4 s: a stale resume needed a cancel + re-set, but the driver's next
    pull resumed the DI before DI_state ever showed STANDBY."""
    s, can = StockCCSpoofer(), MagicMock()
    cs = spoof_cs(di="ENABLED")
    cs.v_cruise_actual_kph = 49.9
    cs.out.vEgo = 60.9 * CV.KPH_TO_MS
    cs.preap_cc_engage_needed = True
    run(s, cs, can, range(120))
    assert sent_buttons(can).count(CruiseButtons.CANCEL) >= 2


class TestStockCcLongSync:

  def make(self, di="STANDBY"):
    eng = PreAPEngagement(True, 400)
    eng.cruiseEnabled = True
    eng.enableLongControl = True
    eng.pedal_speed_kph = 70.0
    cs = SimpleNamespace(engagement=eng, cruiseEnabled=True, enableLongControl=True,
                         di_cruise_state=di)
    ctrl = SimpleNamespace(stock_cc=StockCCSpoofer(), di_lost_frames=0,
                           CP=SimpleNamespace(openpilotLongitudinalControl=True))
    return ctrl, cs, eng

  def test_failed_engage_drops_long_keeps_lateral(self):
    ctrl, cs, eng = self.make()
    ctrl.stock_cc.engage_failed = True
    CarController._sync_stock_cc_long(ctrl, cs)
    assert eng.cruiseEnabled and not eng.enableLongControl
    assert not cs.enableLongControl
    assert eng.longCtrlEvent == "pccDisabled"

  def test_di_gone_for_too_long_drops_long(self):
    ctrl, cs, eng = self.make(di="STANDBY")
    for _ in range(DI_LOST_FRAMES - 1):
      CarController._sync_stock_cc_long(ctrl, cs)
    assert eng.enableLongControl
    CarController._sync_stock_cc_long(ctrl, cs)
    assert not eng.enableLongControl and eng.cruiseEnabled

  def test_running_cc_keeps_long(self):
    ctrl, cs, eng = self.make(di="ENABLED")
    for _ in range(DI_LOST_FRAMES * 2):
      CarController._sync_stock_cc_long(ctrl, cs)
    assert eng.enableLongControl

  def test_own_engage_in_flight_is_not_a_loss(self):
    ctrl, cs, eng = self.make(di="STANDBY")
    ctrl.stock_cc.cc_engage_phase = 1
    for _ in range(DI_LOST_FRAMES * 2):
      CarController._sync_stock_cc_long(ctrl, cs)
    assert eng.enableLongControl


def acc_cc(accel):
  return SimpleNamespace(longActive=True, actuators=SimpleNamespace(accel=accel))


def acc_cs(*, v_mph, set_mph, ceil_mph, buttons=0, a_ego=0.0):
  return SimpleNamespace(
    cruiseEnabled=True, enableLongControl=True, di_cruise_state="ENABLED", speed_units="MPH",
    v_cruise_actual_kph=set_mph * CV.MPH_TO_KPH, pedal_speed_kph=ceil_mph * CV.MPH_TO_KPH,
    cruise_buttons=buttons,
    out=SimpleNamespace(vEgo=v_mph * CV.MPH_TO_MS, gasPressed=False, aEgo=a_ego),
    engagement=SimpleNamespace(last_stalk_non_cancel_ms=-100000),
  )


class TestControllerPacing:

  def setup_method(self):
    self.t_ms = 1_000_000
    vacc._current_time_millis = lambda: self.t_ms

  def teardown_method(self):
    import time
    vacc._current_time_millis = lambda: int(round(time.time() * 1000))

  def step(self, ctrl, cc, cs, ms):
    self.t_ms += ms
    return ctrl.update(cc, cs, frame=self.t_ms // 10)

  def test_no_first_detent_press_right_after_a_second_detent_one(self):
    """57.6 s: our DN_2ND took the set 43 -> 38 with the ceiling at 40; the
    UP_1ST that followed 600 ms later moved it +5, not +1, and looped."""
    ctrl = NoPedalACCController()
    btn = ctrl.update(acc_cc(-0.5), acc_cs(v_mph=42.5, set_mph=43, ceil_mph=40), frame=0)
    assert btn == CruiseButtons.DECEL_2ND
    cs = acc_cs(v_mph=42.5, set_mph=38, ceil_mph=40)
    t = 0
    while t + AUTO_ACTION_SPACING_MS < SECOND_DETENT_SETTLE_MS:
      t += AUTO_ACTION_SPACING_MS
      assert self.step(ctrl, acc_cc(+0.3), cs, AUTO_ACTION_SPACING_MS) is None
    self.t_ms += SECOND_DETENT_SETTLE_MS - t
    assert ctrl.update(acc_cc(+0.3), cs, frame=0) == CruiseButtons.RES_ACCEL

  def test_driver_second_detent_press_arms_the_settle_too(self):
    """56.4 s: it was the driver's DN_2ND that started the loop."""
    ctrl = NoPedalACCController()
    ctrl.update(acc_cc(+0.3), acc_cs(v_mph=42.5, set_mph=38, ceil_mph=40,
                                     buttons=CruiseButtons.DECEL_2ND), frame=0)
    cs = acc_cs(v_mph=42.5, set_mph=38, ceil_mph=40)
    assert self.step(ctrl, acc_cc(+0.3), cs, 700) is None
    self.t_ms += SECOND_DETENT_SETTLE_MS
    assert ctrl.update(acc_cc(+0.3), cs, frame=0) == CruiseButtons.RES_ACCEL

  def test_content_planner_does_not_walk_the_set_down(self):
    """634.8 s: aReq -0.01, set 40 with the car at 39.1 -> DN_1ST."""
    ctrl = NoPedalACCController()
    assert ctrl.update(acc_cc(-0.01), acc_cs(v_mph=39.1, set_mph=40, ceil_mph=41), frame=0) is None

  def test_content_planner_does_not_walk_the_set_up(self):
    """635.4 s: aReq 0.00 right after that DN -> the ceiling floor pressed UP."""
    ctrl = NoPedalACCController()
    assert ctrl.update(acc_cc(0.0), acc_cs(v_mph=39.1, set_mph=39, ceil_mph=41), frame=0) is None

  def test_ceiling_still_enforced_inside_the_hold_band(self):
    ctrl = NoPedalACCController()
    btn = ctrl.update(acc_cc(0.0), acc_cs(v_mph=42, set_mph=43, ceil_mph=41), frame=0)
    assert btn == CruiseButtons.DECEL_SET

  def test_real_demands_still_move_the_set(self):
    ctrl = NoPedalACCController()
    assert ctrl.update(acc_cc(+0.3), acc_cs(v_mph=39, set_mph=39, ceil_mph=45), frame=0) == CruiseButtons.RES_ACCEL
    ctrl = NoPedalACCController()
    assert ctrl.update(acc_cc(-0.5), acc_cs(v_mph=40, set_mph=41, ceil_mph=45), frame=0) == CruiseButtons.DECEL_SET


class TestDecelCadence(TestControllerPacing):
  """Drives 00000156/157: with the set 1 mph or more above the planner's target,
  the press was held by the 600 ms spacing 63-71% of the time."""

  def test_repeated_down_presses_go_at_the_faster_cadence(self):
    ctrl = NoPedalACCController()
    assert ctrl.update(acc_cc(-0.5), acc_cs(v_mph=40, set_mph=41, ceil_mph=45), frame=0) == CruiseButtons.DECEL_SET
    cs = acc_cs(v_mph=40, set_mph=40, ceil_mph=45)
    assert self.step(ctrl, acc_cc(-0.5), cs, DECEL_REPEAT_SPACING_MS - 10) is None
    assert self.step(ctrl, acc_cc(-0.5), cs, 10) == CruiseButtons.DECEL_SET

  def test_reversal_still_waits_the_full_spacing(self):
    ctrl = NoPedalACCController()
    assert ctrl.update(acc_cc(-0.5), acc_cs(v_mph=40, set_mph=41, ceil_mph=45), frame=0) == CruiseButtons.DECEL_SET
    cs = acc_cs(v_mph=40, set_mph=40, ceil_mph=45)
    assert self.step(ctrl, acc_cc(+0.3), cs, DECEL_REPEAT_SPACING_MS) is None
    assert self.step(ctrl, acc_cc(+0.3), cs, AUTO_ACTION_SPACING_MS - DECEL_REPEAT_SPACING_MS) == CruiseButtons.RES_ACCEL

  def test_up_presses_keep_the_full_spacing(self):
    ctrl = NoPedalACCController()
    assert ctrl.update(acc_cc(+0.3), acc_cs(v_mph=39, set_mph=39, ceil_mph=45), frame=0) == CruiseButtons.RES_ACCEL
    cs = acc_cs(v_mph=39, set_mph=40, ceil_mph=45)
    assert self.step(ctrl, acc_cc(+0.6), cs, DECEL_REPEAT_SPACING_MS) is None
    assert self.step(ctrl, acc_cc(+0.6), cs, AUTO_ACTION_SPACING_MS - DECEL_REPEAT_SPACING_MS) == CruiseButtons.RES_ACCEL
