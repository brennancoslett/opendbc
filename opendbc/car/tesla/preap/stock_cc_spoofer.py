"""Stock-CC stalk spoofer.

Translates engagement-FSM stalk intent (CS.preap_cc_cancel_needed,
CS.preap_cc_engage_needed) into 0x45 STW_ACTN_RQ CAN frames the Tesla DI obeys.
Owns the cancel-pending and ENGAGING state machines, the DI-cruiseState edge
events for teslaCCEngaged/Disengaged, and the cadence/timing of spoof TX.

Independent of pedal mode: runs every carcontroller tick. The pedal-control
side and this module communicate exclusively through CarState flags so
neither has to reach into the other's state.
"""
import time

from opendbc.car.carlog import carlog
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.tesla.values import CruiseButtons


def _current_time_millis():
  return int(round(time.time() * 1000))


# Phases
_PHASE_IDLE = 0
_PHASE_ENGAGING = 1
_PHASE_RENORM = 2

# Delay between cancel-pending becoming true and CANCEL hitting the bus.
# Lets pedal mode (when engaging) establish control before the DI drops.
CANCEL_DELAY_FRAMES = 10  # 100 ms at 100 Hz

# Max time to keep retrying SET_ACCEL before giving up. The DI may stay in
# STANDBY (e.g. below min cruise speed) and never accept the engage. Long
# enough to cover waiting out our own CANCEL (CANCEL_SETTLE_FRAMES) plus a few
# retries at ENGAGE_RETRY_FRAMES.
CC_ENGAGE_TIMEOUT_FRAMES = 150  # 1.5 s at 100 Hz

# How long an ENABLED reading is untrustworthy after we TX a CANCEL. Measured on
# drive 00000156--3d23a3e6e5: a CANCEL shows up in DI_state 105-107 ms after it
# is sent, and DI_state itself only arrives at 10 Hz, so a reading can be up to
# ~210 ms stale. Until the DI has been seen to leave ENABLED (or this has
# passed), ENABLED just means the cancel hasn't landed yet. Trusting it is what
# broke quick double-pulls on that drive (518.9 s, 524.0 s): the second pull's
# engage saw the stale ENABLED, called the engage done, and the first pull's
# cancel then landed -- lateral on, stock CC off, openpilot showing long active.
CANCEL_SETTLE_FRAMES = 30  # 300 ms

# Spacing between SET_ACCEL / DECEL_SET retries. A retry sent before DI_state
# can reflect the previous press reads a pre-press state, so it double-presses
# (+1 mph) when both land.
ENGAGE_RETRY_FRAMES = 30  # 300 ms

# Minimum spacing between any two speed presses this module sends, whichever
# path sends them (engage retry, renorm DN, no-pedal ACC modulation). The panda
# backstop (PREAP_SPEED_BUTTON_TX_MIN_INTERVAL_US, 200 ms) must stay below this:
# drive 00000157--7eb3c628fd had it equal, at 300 ms, and the panda rejected
# retries that arrived 299.x ms after the previous press (88.29 s, 98.29 s), and
# a renorm DN sent 200 ms after the engage press (136.49 s).
SPEED_PRESS_MIN_FRAMES = 30  # 300 ms

# A CANCEL asked for while the DI is STANDBY/OFF with no stored set speed has
# nothing to cancel: the stalk pull is a RESUME, and with no set speed stored
# it does not engage the DI. Drive 00000157--7eb3c628fd (87.7 s, 97.2 s) and
# 00000156--3d23a3e6e5 (38.6 s), each the first engage of the drive: the
# first-pull "lateral only" CANCEL went out anyway, and the SET that followed
# never engaged the DI -- 7 SET presses landed, none took. The two first engages
# that did take (104.4 s, 39.2 s) both had a driver pull after our last CANCEL.
# So instead of sending it blind, watch: send the CANCEL the moment the DI shows
# engaged inside this window, otherwise drop it. A cancel that is needed is
# never later than the DI_state frame that shows the engagement.
CANCEL_WATCH_FRAMES = 50  # 500 ms
_DI_ENGAGED_STATES = ("ENABLED", "OVERRIDE", "STANDSTILL", "PRE_CANCEL")

# Stop retrying this long before the engage timeout, so a press that lands late
# (CAN + DI_state latency) is seen before the engage is declared failed.
ENGAGE_LAST_TRY_MARGIN_FRAMES = CANCEL_SETTLE_FRAMES

# Stale-resume normalization. The physical stalk pull is a RESUME gesture on
# the pre-AP DI: it re-enables the CC at the STORED set speed before any spoof
# lands, so a double-pull after an earlier faster cruise leaves the DI chasing
# the old number (observed 2026-07-14 drive 3: pull at 25 mph resumed a stale
# 48 mph set toward a lead). When ENGAGING finds the DI ENABLED with a set
# speed far from the current speed, cancel and re-set with a down-detent
# (up/down from STANDBY sets at current speed per the owner's manual; the
# pull-toward gesture is the only resume). Fails safe: if the DN press is
# ignored the overall timeout fires and the CC stays off.
STALE_SET_TOLERANCE_KPH = 8.1   # one full stalk step (5 mph); a fresh engage lands within a half step
RENORM_MAX_ROUNDS = 2
CC_RENORM_TIMEOUT_FRAMES = 250  # 2.5 s overall once renormalization starts (engage itself can take 1.5 s)


class StockCCSpoofer:
  """Stalk-spoof state machine. One TX slot per `frame % 10 == 0`."""

  def __init__(self):
    self.cc_engage_phase = _PHASE_IDLE
    self.cc_engage_start_frame = 0
    self.cancel_pending = False
    self.cancel_frame = -1_000_000
    self.prev_di_cc_engaged = False
    self.pcc_event = None
    self.renorm_rounds = 0
    self.renorm_seen_standby = False
    # No-pedal ACC speed-press request; one-shot, consumed at the next TX slot
    self.requested_button = None
    # Our most recent CANCEL, and whether the DI has been seen out of ENABLED
    # since -- together they say whether an ENABLED reading can be believed.
    self.last_cancel_tx_frame = -1_000_000
    self.cancel_seen_landed = True
    self.last_engage_try_frame = -1_000_000
    # One-shot: an engage gave up with the DI not ENABLED. The carcontroller
    # drops longitudinal so openpilot stops claiming a speed control that the
    # car isn't running.
    self.engage_failed = False
    # Frame of our last speed press (any path); see SPEED_PRESS_MIN_FRAMES
    self.last_speed_tx_frame = -1_000_000
    # Last frame of a cancel watch, or -1 (see CANCEL_WATCH_FRAMES)
    self.cancel_watch_until = -1
    self._frame = 0
    self._speed_press_held = False

  def request_button(self, button):
    """Queue a no-pedal ACC speed press (UP/DN 1ST/2ND) for the next TX slot.

    CANCEL must not come through here -- route it via CS.preap_cc_cancel_needed
    so it gets the cancel-pending machinery and echo filtering.
    """
    if button == CruiseButtons.CANCEL:
      carlog.error("StockCC: CANCEL routed via request_button -- dropped; use preap_cc_cancel_needed")
      return
    self.requested_button = button

  def update(self, CS, frame, tesla_can, can_bus_party):
    can_sends = []
    self._frame = frame
    self.engage_failed = False
    di_now = getattr(CS, "di_cruise_state", "OFF")
    if di_now != "ENABLED":
      self.cancel_seen_landed = True
    cancel_in_flight = (not self.cancel_seen_landed
                        and (frame - self.last_cancel_tx_frame) < CANCEL_SETTLE_FRAMES)

    # --- Bridge engagement-FSM intent to internal state ---
    if getattr(CS, "preap_cc_cancel_needed", False):
      # Latch cancel_frame on the RISING edge only. No-pedal ACC asserts
      # preap_cc_cancel_needed every frame through a sustained decel CANCEL;
      # re-stamping cancel_frame each frame kept (frame - cancel_frame) at 0, so
      # cancel_ready (>= CANCEL_DELAY_FRAMES) never became true and the CANCEL
      # was never sent — drive 00000003--a061fe2143 (f5540+) commanded CANCEL
      # for ~1.8 s with the DI still ENABLED until the driver intervened. The
      # old one-shot engagement-FSM cancel set the flag for a single frame and
      # so never hit this. Latching from the first request keeps the ~100 ms
      # pedal-handoff delay while still firing; after each send cancel_pending
      # clears and a still-asserted request re-arms, re-sending every ~100 ms
      # until the DI drops.
      if self._nothing_to_cancel(CS, di_now):
        if not self.cancel_pending:
          self.cancel_watch_until = frame + CANCEL_WATCH_FRAMES
      else:
        if not self.cancel_pending:
          self.cancel_frame = frame
        self.cancel_pending = True
      # Cancel beats engage: abort any in-flight ENGAGING.
      self.cc_engage_phase = _PHASE_IDLE
      CS.preap_cc_cancel_needed = False

    if self.cancel_watch_until >= 0:
      if di_now in _DI_ENGAGED_STATES:
        # The DI engaged after all: cancel now, with no pedal-handoff delay.
        carlog.warning("StockCC: DI %s during cancel watch -- cancelling", di_now)
        self.cancel_watch_until = -1
        self.cancel_pending = True
        self.cancel_frame = frame - CANCEL_DELAY_FRAMES
      elif frame > self.cancel_watch_until:
        self.cancel_watch_until = -1

    if getattr(CS, "preap_cc_engage_needed", False) and self.cc_engage_phase == _PHASE_IDLE:
      # The driver now wants stock CC on: a watch left by the first pull must
      # not cancel the engagement this starts.
      self.cancel_watch_until = -1
      self.cc_engage_phase = _PHASE_ENGAGING
      self.cc_engage_start_frame = frame
      self.last_engage_try_frame = -1_000_000
      self.renorm_rounds = 0
      carlog.debug("StockCC: ENGAGING (di=%s)", getattr(CS, "di_cruise_state", "OFF"))
      CS.preap_cc_engage_needed = False

    # --- TX one frame per 10ms slot (frame % 10 == 0) ---
    cancel_ready = (frame - self.cancel_frame) >= CANCEL_DELAY_FRAMES
    timeout_limit = CC_ENGAGE_TIMEOUT_FRAMES if self.renorm_rounds == 0 else CC_RENORM_TIMEOUT_FRAMES
    if self.cancel_pending and cancel_ready and frame % 10 == 0:
      sent = self._send(CS, tesla_can, can_bus_party, CruiseButtons.CANCEL)
      if sent is not None:
        can_sends.append(sent)
        self.cancel_pending = False
        self._note_cancel_tx(frame)
    elif self.cc_engage_phase == _PHASE_ENGAGING and frame % 10 == 0:
      di_state = di_now
      elapsed = frame - self.cc_engage_start_frame
      timed_out = elapsed >= timeout_limit
      if timed_out:
        carlog.warning("StockCC: engage timeout after %d frames (di=%s)", elapsed, di_state)
        self.cc_engage_phase = _PHASE_IDLE
        self.engage_failed = di_state != "ENABLED"
      elif cancel_in_flight:
        # Our CANCEL hasn't shown up in DI_state yet: ENABLED here is stale.
        pass
      elif di_state == "ENABLED":
        if self._set_speed_stale(CS):
          if self.renorm_rounds >= RENORM_MAX_ROUNDS:
            carlog.warning("StockCC: stale set persists after %d renorm rounds — giving up",
                           self.renorm_rounds)
            self.cc_engage_phase = _PHASE_IDLE
          else:
            self.renorm_rounds += 1
            carlog.warning("StockCC: stale resume (set=%.1fkph vEgo=%.1fkph) — cancel + re-set, round %d",
                           getattr(CS, "v_cruise_actual_kph", 0.0), CS.out.vEgo * CV.MS_TO_KPH,
                           self.renorm_rounds)
            sent = self._send(CS, tesla_can, can_bus_party, CruiseButtons.CANCEL)
            if sent is not None:
              can_sends.append(sent)
              self._stamp_spoof(CS)
              self._note_cancel_tx(frame)
              self.renorm_seen_standby = False
              self.cc_engage_phase = _PHASE_RENORM
        else:
          carlog.debug("StockCC: ENABLED — exiting ENGAGING")
          self.cc_engage_phase = _PHASE_IDLE
      elif (frame - self.last_engage_try_frame >= ENGAGE_RETRY_FRAMES
            and elapsed < timeout_limit - ENGAGE_LAST_TRY_MARGIN_FRAMES):
        sent = self._send(CS, tesla_can, can_bus_party, CruiseButtons.SET_ACCEL)
        if sent is not None:
          can_sends.append(sent)
          self.last_engage_try_frame = frame
    elif self.cc_engage_phase == _PHASE_RENORM and frame % 10 == 0:
      di_state = getattr(CS, "di_cruise_state", "OFF")
      if (frame - self.cc_engage_start_frame) >= timeout_limit:
        carlog.warning("StockCC: renorm timeout after %d frames (di=%s)",
                       frame - self.cc_engage_start_frame, di_state)
        self.cc_engage_phase = _PHASE_IDLE
        self.engage_failed = di_state != "ENABLED"
      elif not self.renorm_seen_standby and di_state == "ENABLED" and \
          frame - self.last_cancel_tx_frame >= CANCEL_SETTLE_FRAMES + ENGAGE_RETRY_FRAMES:
        # The cancel never showed: most often the driver's next pull of the
        # same burst resumed the DI inside one DI_state period (269.4 s on
        # 00000156). Cancel again rather than wait out the timeout.
        sent = self._send(CS, tesla_can, can_bus_party, CruiseButtons.CANCEL)
        if sent is not None:
          can_sends.append(sent)
          self._stamp_spoof(CS)
          self._note_cancel_tx(frame)
      elif not self.renorm_seen_standby:
        # Our cancel is in flight; ENABLED here just means the DI hasn't
        # processed it yet (~100 ms CAN latency) — wait for STANDBY before
        # trusting any ENABLED as the DN landing.
        if di_state == "STANDBY":
          self.renorm_seen_standby = True
          # Down-detent from STANDBY sets the CC at the current speed
          sent = self._send(CS, tesla_can, can_bus_party, CruiseButtons.DECEL_SET)
          if sent is not None:
            can_sends.append(sent)
            self._stamp_spoof(CS, speed=True)
            self.last_engage_try_frame = frame
      elif di_state == "ENABLED":
        # DN landed (or the DI resumed again) — ENGAGING re-checks staleness
        self.cc_engage_phase = _PHASE_ENGAGING
      elif di_state == "STANDBY" and frame - self.last_engage_try_frame >= ENGAGE_RETRY_FRAMES:
        # DN not accepted yet — retry until the timeout caps it
        sent = self._send(CS, tesla_can, can_bus_party, CruiseButtons.DECEL_SET)
        if sent is not None:
          can_sends.append(sent)
          self._stamp_spoof(CS, speed=True)
          self.last_engage_try_frame = frame
    elif self.requested_button is not None and not self.cancel_pending and frame % 10 == 0:
      # No-pedal ACC speed press -- lowest priority: cancel and engage always win
      sent = self._send(CS, tesla_can, can_bus_party, self.requested_button)
      if sent is not None:
        can_sends.append(sent)
        # Stamp the FSM so the RX echo of this frame isn't read as a human press
        self._stamp_spoof(CS, speed=True)
        self.requested_button = None
      elif not self._speed_press_held:
        self.requested_button = None
      # else: held only by SPEED_PRESS_MIN_FRAMES -- keep it for the next slot

    # A queued speed press is stale after its slot chance passes with a
    # cancel/engage in flight -- drop it rather than fire it late.
    if self.cancel_pending or self.cc_engage_phase != _PHASE_IDLE:
      self.requested_button = None

    # --- Edge events for teslaCCEngaged / teslaCCDisengaged ---
    di_cc_engaged = getattr(CS, "di_cruise_state", "OFF") == "ENABLED"
    if di_cc_engaged and not self.prev_di_cc_engaged:
      self.pcc_event = "teslaCCEngaged"
    elif not di_cc_engaged and self.prev_di_cc_engaged:
      self.pcc_event = "teslaCCDisengaged"
    else:
      self.pcc_event = None
    self.prev_di_cc_engaged = di_cc_engaged

    return can_sends

  @staticmethod
  def _nothing_to_cancel(CS, di_now):
    """DI disengaged with no stored set speed: a stalk pull cannot have resumed it."""
    return di_now in ("STANDBY", "OFF") and getattr(CS, "v_cruise_actual_kph", 0.0) <= 0.0

  def _note_cancel_tx(self, frame):
    self.last_cancel_tx_frame = frame
    self.cancel_seen_landed = False

  def _set_speed_stale(self, CS):
    """DI ENABLED at a set speed far from the current speed = stale resume."""
    v_set = getattr(CS, "v_cruise_actual_kph", 0.0)
    if v_set <= 0:
      return False
    return abs(v_set - CS.out.vEgo * CV.MS_TO_KPH) > STALE_SET_TOLERANCE_KPH

  def _stamp_spoof(self, CS, speed=False):
    """Stamp the FSM echo windows so our own frames aren't read as human presses."""
    engagement = getattr(CS, "engagement", None)
    if engagement is None:
      return
    now = _current_time_millis()
    engagement.preap_last_cc_spoof_ms = now
    if speed:
      engagement.preap_last_speed_spoof_ms = now

  def _send(self, CS, tesla_can, can_bus_party, button):
    msg_stw = getattr(CS, "msg_stw_actn_req", None)
    if msg_stw is None:
      return None
    self._speed_press_held = False
    if button not in (CruiseButtons.CANCEL, CruiseButtons.MAIN):
      # Speed press: hold it (the caller retries next slot) until spaced out
      if self._frame - self.last_speed_tx_frame < SPEED_PRESS_MIN_FRAMES:
        self._speed_press_held = True
        return None
      self.last_speed_tx_frame = self._frame
    counter = (int(msg_stw.get("MC_STW_ACTN_RQ", 0)) + 1) % 16
    return tesla_can.create_action_request(button, can_bus_party, counter, msg_stw)
