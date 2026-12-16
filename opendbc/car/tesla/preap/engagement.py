from opendbc.car import structs
from opendbc.car.carlog import carlog
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.tesla.values import CruiseButtons

ButtonType = structs.CarState.ButtonEvent.Type

# Echo filter windows: suppress auto-cancel echoes from spoofed stalk messages
CANCEL_ECHO_WINDOW_MS = 600
SPOOF_ECHO_WINDOW_MS = 300
# Auto resume: the brake has to come off with the car stopped, not rolling.
AUTO_RESUME_MAX_SPEED = 0.5  # m/s


class PreAPEngagement:
  """Pre-AP engagement FSM: double-pull detection, target speed, brake override, CC spoof flags."""

  def __init__(self, double_pull_enabled, double_pull_window_ms,
               map_speed_pull_count=4):
    self.enableDoublePull = double_pull_enabled
    self.double_pull_window_ms = double_pull_window_ms
    self.map_speed_pull_count = map_speed_pull_count

    self.cruiseEnabled = False
    self.enableLongControl = False
    self.enableJustCC = False
    self.pending_enable = False

    self.stalk_pull_time_ms = 0
    self.prev_stalk_pull_time_ms = -1000
    self.stalk_pull_count = 0

    self.pedal_speed_kph = 0.0
    # Survives disengagement on purpose: it is what a resume returns to. Only
    # a process restart clears it.
    self.last_set_speed_kph = 0.0
    self.longCtrlEvent = None
    # Single-frame result of a map-speed pull, published as a carState flag.
    self.map_speed_event = None
    self.pedal_unavailable = False

    self.preap_cc_cancel_needed = False
    self.preap_cc_engage_needed = False
    self.preap_last_cc_spoof_ms = 0
    # Stamped when the spoofer TXes a speed-adjust button (renorm, or a no-pedal
    # ACC press), so the RX echo of our own frame isn't mistaken for a human
    # press (see _is_speed_spoof_echo).
    self.preap_last_speed_spoof_ms = -10000
    self.pending_cancel_at_ms = 0

    self.preap_brake_pressed_prev = False
    # Set when the brake took longitudinal away and auto resume may give it back.
    self.auto_resume_armed = False
    self.last_stalk_non_cancel_ms = -10000
    self.prev_steering_disengage = False

  def _drop_longitudinal_keep_lateral(self):
    was_long_active = self.enableLongControl
    if self.cruiseEnabled:
      self.enableLongControl = False
      self.enableJustCC = True
      self.pending_enable = False
      self._clear_target_speed()
      if was_long_active:
        self.longCtrlEvent = "pccDisabled"

  def _clear_target_speed(self):
    """Drop the active target, remembering it as what a resume returns to.

    Every path that gives up longitudinal goes through here, so the memory is
    the speed that was set when control was last handed back -- which is what
    a resume means. Capturing at engage instead would be wrong: engaging
    records whatever the car happens to be doing, so re-engaging after slowing
    for traffic would overwrite the very speed the driver wants back.
    """
    if self.pedal_speed_kph > 0.0:
      self.last_set_speed_kph = self.pedal_speed_kph
    self.pedal_speed_kph = 0.0

  def _clear_pedal_unavailable(self):
    self.pedal_unavailable = False

  def handle_pedal_unavailable(self):
    """Drop pedal longitudinal, keep lateral, and latch a publishable fault."""
    self.pedal_unavailable = True
    self._drop_longitudinal_keep_lateral()

  def handle_stock_cc_lost(self, reason):
    """Stock CC isn't running while the FSM holds longitudinal: drop long, keep lateral.

    Without a pedal the DI's own cruise is the only speed control. If it never
    came up (engage failed) or has gone away (DI cancelled, or our hand-off
    cancel with no brake to follow), keeping enableLongControl would show the
    driver an engaged speed control that nothing is running. Dropping it raises
    the ordinary cruise-disabled prompt; a fresh double-pull re-arms.
    """
    if self.cruiseEnabled and self.enableLongControl:
      carlog.warning("PreAP stock CC lost (%s) -- dropping longitudinal, keeping lateral", reason)
      self._drop_longitudinal_keep_lateral()

  def handle_steering_disengage(self, steering_disengage):
    """Reset engagement on steering disengage rising edge."""
    if steering_disengage and not self.prev_steering_disengage:
      self.auto_resume_armed = False
      was_long_active = self.enableLongControl
      self.cruiseEnabled = False
      self.enableLongControl = False
      self.enableJustCC = False
      self.pending_enable = False
      self._clear_target_speed()
      self.stalk_pull_time_ms = 0
      self.prev_stalk_pull_time_ms = -1000
      self.stalk_pull_count = 0
      self.pending_cancel_at_ms = 0
      self._clear_pedal_unavailable()
      if was_long_active:
        self.longCtrlEvent = "pccDisabled"
    self.prev_steering_disengage = steering_disengage

  def process_buttons(self, cruise_buttons, prev_cruise_buttons, curr_time_ms,
                      v_ego, speed_units, use_pedal, pedal_long_allowed,
                      long_control_allowed, real_brake_pressed, di_cruise_state="OFF",
                      map_speed_target_kph=0.0, no_pedal_acc=False, auto_resume=False):
    button_events = []
    # No-pedal ACC and pedal long both own a software set-speed target
    # (pedal_speed_kph). No-pedal ACC uses it as the set-speed ceiling.
    long_target_owned = pedal_long_allowed or no_pedal_acc
    long_control_allowed = long_control_allowed and (not use_pedal or not real_brake_pressed)

    # Stalk-spoof intent flags are single-frame events. Clear at the top so
    # downstream consumers (StockCCSpoofer) see them only on the frame they
    # are produced.
    self.preap_cc_cancel_needed = False
    self.preap_cc_engage_needed = False
    self.map_speed_event = None

    # MAIN button: rising edge only
    if cruise_buttons == CruiseButtons.MAIN and prev_cruise_buttons != CruiseButtons.MAIN:
      # The driver has taken engagement into their own hands.
      self.auto_resume_armed = False
      carlog.debug("STALK MAIN | cruiseEnabled=%s enableLong=%s pending=%s pedal=%s doublePull=%s",
                   self.cruiseEnabled, self.enableLongControl, self.pending_enable,
                   use_pedal, self.enableDoublePull)
      if self.enableDoublePull:
        self._handle_double_pull(curr_time_ms, v_ego, speed_units,
                                 use_pedal, pedal_long_allowed, long_control_allowed,
                                 di_cruise_state, map_speed_target_kph, no_pedal_acc)
      else:
        carlog.debug("STALK single-pull engage — full control")
        self.cruiseEnabled = True
        self.pending_enable = False
        self.enableLongControl = long_control_allowed
        self.enableJustCC = not long_control_allowed
        if pedal_long_allowed and self.enableLongControl:
          self._clear_pedal_unavailable()
        if long_target_owned and self.enableLongControl:
          self.pedal_speed_kph = self._capture_target_speed(v_ego, speed_units)
        else:
          self._clear_target_speed()
        if not use_pedal and di_cruise_state == "STANDBY":
          self.preap_cc_engage_needed = True
          self.preap_last_cc_spoof_ms = curr_time_ms

    if cruise_buttons != prev_cruise_buttons:
      be = self._make_button_event(cruise_buttons, prev_cruise_buttons, curr_time_ms,
                                   v_ego, speed_units, use_pedal, no_pedal_acc)
      button_events.append(be)

    # Double-pull window expired
    if self.pending_enable:
      if curr_time_ms - self.stalk_pull_time_ms > self.double_pull_window_ms:
        self.pending_enable = False

    # Brake drops longitudinal while keeping lateral. Pedal mode: NAP owns
    # throttle and must let go. No-pedal ACC: the DI cancels stock CC natively
    # on brake -- the FSM follows so ACC doesn't try to re-modulate a dead CC.
    # Use the level so engagement cannot acquire pedal authority under a
    # brake that was already held before the stalk request.
    if use_pedal or no_pedal_acc:
      if real_brake_pressed and self.cruiseEnabled and self.enableLongControl:
        carlog.debug("BRAKE held — dropping longitudinal")
        self._drop_longitudinal_keep_lateral()
        # Pedal mode only: NAP owns the throttle there, so giving longitudinal
        # back is a flag flip. Without a pedal it would take a stalk spoof on a
        # DI that has just cancelled itself.
        self.auto_resume_armed = auto_resume and pedal_long_allowed
    self._update_auto_resume(auto_resume, real_brake_pressed, v_ego, long_control_allowed)
    self.preap_brake_pressed_prev = real_brake_pressed

    return button_events

  def _update_auto_resume(self, auto_resume, real_brake_pressed, v_ego, long_control_allowed):
    """Give longitudinal back when the brake comes off at a stop.

    Armed only by the brake taking longitudinal away; lateral has to have stayed
    on the whole time, and anything else the driver does with engagement (a
    stalk pull, a steering disengage, a cancel) disarms it. Released while still
    rolling, it disarms instead: the driver braked to slow down, not to stop,
    and gets the ordinary lateral-only behaviour. Resumes at the speed that was
    set, the one _clear_target_speed remembered when the brake took over.
    """
    if not self.auto_resume_armed:
      return
    if not auto_resume or not self.cruiseEnabled or self.enableLongControl:
      self.auto_resume_armed = False
      return
    if real_brake_pressed:
      return
    self.auto_resume_armed = False
    if v_ego > AUTO_RESUME_MAX_SPEED or not long_control_allowed or self.last_set_speed_kph <= 0.0:
      return
    carlog.debug("BRAKE released at a stop — resuming %.1f kph", self.last_set_speed_kph)
    self.enableLongControl = True
    self.enableJustCC = False
    self.pending_enable = False
    self._clear_pedal_unavailable()
    self.pedal_speed_kph = self.last_set_speed_kph
    self.longCtrlEvent = "pccEnabled"

  def check_can_engage(self, door_open, gear_shifter, seatbelt_unlatched):
    """Check engagement prerequisites. Resets state if blocked."""
    in_drive = gear_shifter == structs.CarState.GearShifter.drive
    can_engage = not door_open and in_drive and not seatbelt_unlatched
    if not can_engage and self.cruiseEnabled:
      carlog.debug("ENGAGE BLOCKED: door=%s gear=%s seatbelt=%s", door_open, gear_shifter, seatbelt_unlatched)
      self.cruiseEnabled = False
      self.enableLongControl = False
      self.enableJustCC = False
      self.pending_enable = False
      self._clear_pedal_unavailable()
    return can_engage

  def _handle_double_pull(self, curr_time_ms, v_ego, speed_units,
                          use_pedal, pedal_long_allowed, long_control_allowed,
                          di_cruise_state="OFF", map_speed_target_kph=0.0, no_pedal_acc=False):
    self.prev_stalk_pull_time_ms = self.stalk_pull_time_ms
    gap_ms = curr_time_ms - self.stalk_pull_time_ms
    self.stalk_pull_time_ms = curr_time_ms
    double_pull = gap_ms < self.double_pull_window_ms

    self.stalk_pull_count = self.stalk_pull_count + 1 if double_pull else 1

    # Third pull of one burst: resume the remembered set speed instead of
    # re-capturing the current one. The double-pull has already engaged by
    # now, so this only retargets -- it never engages on its own.
    #
    # It shares double_pull_window_ms rather than getting a longer one of its
    # own. Outside that window a lone pull means "drop to lateral", and
    # stretching the resume window would turn a slightly-late third tap from
    # that de-escalation into an acceleration, which is the wrong direction
    # for a mistap to fail in.
    #
    # Falls through whenever a resume is unavailable, which leaves stock-CC
    # mode -- where the DI owns the set speed, not NAP -- exactly as it was.
    # Fourth pull: take the MCU's map speed limit plus the driver's offset.
    # It sits above the resume rather than replacing it because the two answer
    # different questions -- resume returns the speed you chose, this proposes
    # the one the road is posted at. Checked first so a fourth tap is never
    # swallowed by the third's behaviour.
    if double_pull and self.stalk_pull_count >= self.map_speed_pull_count:
      if self._apply_map_speed_limit(use_pedal, pedal_long_allowed, map_speed_target_kph, no_pedal_acc):
        return

    if double_pull and self.stalk_pull_count >= 3:
      if self._resume_remembered_speed(use_pedal, pedal_long_allowed, no_pedal_acc):
        return

    if double_pull:
      self.pending_cancel_at_ms = 0
      carlog.debug("STALK double-pull (dt=%dms)", self.stalk_pull_time_ms - self.prev_stalk_pull_time_ms)
      self.cruiseEnabled = True
      self.pending_enable = False
      self.enableLongControl = long_control_allowed
      self.enableJustCC = not long_control_allowed
      if pedal_long_allowed and self.enableLongControl:
        self._clear_pedal_unavailable()
      if pedal_long_allowed and self.enableLongControl:
        self.longCtrlEvent = "pccEnabled"
        self.pedal_speed_kph = self._capture_target_speed(v_ego, speed_units)
      elif no_pedal_acc and self.enableLongControl:
        # No-pedal ACC ceiling starts at the current speed, like pedal mode
        self.pedal_speed_kph = self._capture_target_speed(v_ego, speed_units)
      else:
        self._clear_target_speed()
      # Always fire engage_needed on a no-pedal double-pull (plain stock CC
      # and no-pedal ACC alike). The first pull already fired an immediate
      # cancel; even if di_cruise_state still reads ENABLED at this frame
      # (CAN lag -- DI hasn't observed the cancel yet), our cancel is
      # in-flight and will land within ~100ms, dropping DI to STANDBY. The
      # spoofer's ENGAGING phase exits cleanly if DI is observed ENABLED on
      # any frame, so a no-op retry costs nothing.
      if not use_pedal:
        self.preap_cc_engage_needed = True
        self.preap_last_cc_spoof_ms = curr_time_ms
    else:
      carlog.debug("STALK first pull — lateral only (window=%dms)", self.double_pull_window_ms)
      was_long_active = self.enableLongControl
      self.cruiseEnabled = True
      self.enableLongControl = False
      self.enableJustCC = True
      self._clear_target_speed()
      self.pending_enable = True
      if was_long_active:
        self.longCtrlEvent = "pccDisabled"
      # No-pedal: the driver's physical MAIN pull engages stock CC at the DI
      # whenever it's armed (STANDBY → ENABLED on the same pull). Fire the
      # cancel immediately so unintended CC engagement is killed within ~100 ms
      # (CANCEL_DELAY_FRAMES + frame slot alignment in the spoofer). A
      # subsequent second pull within the window will set engage_needed and
      # the spoofer will re-engage via SET_ACCEL — visible briefly as a
      # cancel-then-engage flicker, which is the safety-favoring tradeoff.
      if not use_pedal:
        self.preap_cc_cancel_needed = True
        self.preap_last_cc_spoof_ms = curr_time_ms

  def _owns_set_speed(self, use_pedal, pedal_long_allowed, no_pedal_acc):
    """Whether NAP, not the DI, owns the set speed: pedal long, or the no-pedal
    ACC ceiling (which the controller walks the DI's set speed up to)."""
    return ((use_pedal and pedal_long_allowed) or no_pedal_acc) and self.enableLongControl

  def stalk_burst_active(self, curr_time_ms):
    """Whether a run of stalk pulls is still resolving.

    Spans the first pull to the close of the double-pull window, which is
    exactly the period in which the target is provisional: the first pull has
    dropped longitudinal, a second would re-target to the current speed, and a
    third would resume the remembered one.
    """
    if not self.stalk_pull_time_ms:
      return False
    return (curr_time_ms - self.stalk_pull_time_ms) < self.double_pull_window_ms

  def _resume_remembered_speed(self, use_pedal, pedal_long_allowed, no_pedal_acc=False):
    """Retarget to the last set speed. Returns whether it applied.

    A plain double-pull captures the speed the car happens to be doing, which
    is the wrong target after slowing for traffic or an exit -- the driver
    wants the speed they had set, not the one they were dragged down to. This
    only makes sense where NAP owns the target: in stock-CC mode the DI holds
    its own set speed and does its own resume.
    """
    if not self._owns_set_speed(use_pedal, pedal_long_allowed, no_pedal_acc):
      return False
    if self.last_set_speed_kph <= 0.0:
      return False
    carlog.debug("STALK triple-pull — resuming %.1f kph (was %.1f)",
                 self.last_set_speed_kph, self.pedal_speed_kph)
    self.pedal_speed_kph = self.last_set_speed_kph
    return True

  def _apply_map_speed_limit(self, use_pedal, pedal_long_allowed, map_speed_target_kph, no_pedal_acc=False):
    """Retarget to the map speed limit plus offset. Returns whether it applied.

    Same ownership guard as the resume: in stock-CC mode the DI holds the set
    speed and NAP has nothing to write.

    With no usable limit this still consumes the gesture and reports why. The
    alternative -- falling through to the third-pull resume -- would answer a
    request for the posted speed with an unrelated one, and the driver would
    have no way to tell which of the two they got.
    """
    if not self._owns_set_speed(use_pedal, pedal_long_allowed, no_pedal_acc):
      return False

    if map_speed_target_kph <= 0.0:
      carlog.debug("STALK map-speed pull — no usable limit")
      self.map_speed_event = "mapSpeedUnavailable"
      return True

    carlog.debug("STALK map-speed pull — %.1f kph (was %.1f)",
                 map_speed_target_kph, self.pedal_speed_kph)
    self.pedal_speed_kph = min(map_speed_target_kph, 270.0)
    self.map_speed_event = "mapSpeedApplied"
    return True

  def _make_button_event(self, cruise_buttons, prev_cruise_buttons, curr_time_ms,
                         v_ego, speed_units, use_pedal, no_pedal_acc=False):
    be = structs.CarState.ButtonEvent()
    be.pressed = cruise_buttons != CruiseButtons.IDLE
    state = cruise_buttons if be.pressed else prev_cruise_buttons

    if state == CruiseButtons.MAIN:
      be.type = ButtonType.setCruise
      if be.pressed:
        self.last_stalk_non_cancel_ms = curr_time_ms

    elif state == CruiseButtons.CANCEL:
      # Suppress auto-cancel echoes from our spoofed stalk messages
      is_echo = (
        (self.cruiseEnabled and (curr_time_ms - self.last_stalk_non_cancel_ms) < CANCEL_ECHO_WINDOW_MS)
        or ((curr_time_ms - self.preap_last_cc_spoof_ms) < SPOOF_ECHO_WINDOW_MS)
      )
      if not is_echo:
        carlog.debug("STALK CANCEL — disabling all control")
        be.type = ButtonType.cancel
        was_long_active = self.enableLongControl
        self.cruiseEnabled = False
        self.enableLongControl = False
        self.enableJustCC = False
        self.pending_enable = False
        self._clear_target_speed()
        self.stalk_pull_time_ms = 0
        self.prev_stalk_pull_time_ms = -1000
        self.stalk_pull_count = 0
        self.pending_cancel_at_ms = 0
        self._clear_pedal_unavailable()
        if was_long_active:
          self.longCtrlEvent = "pccDisabled"
      else:
        be.type = ButtonType.unknown

    elif CruiseButtons.is_accel(state):
      be.type = ButtonType.accelCruise
      if be.pressed:
        if self._is_speed_spoof_echo(no_pedal_acc, curr_time_ms):
          be.type = ButtonType.unknown
        else:
          self.last_stalk_non_cancel_ms = curr_time_ms
          # No-pedal: the DI handles speed adjust natively from the driver's
          # direct stalk message -- NAP stays out. Mutate our target when we
          # own a software set-speed (pedal long, or the no-pedal ACC ceiling,
          # which must follow the DI so driver presses raise both together).
          if (use_pedal or no_pedal_acc) and self.enableLongControl:
            speed_uom_kph = CV.MPH_TO_KPH if speed_units == "MPH" else 1.0
            actual_kph = int(v_ego * CV.MS_TO_KPH / speed_uom_kph + 0.5) * speed_uom_kph
            if state == CruiseButtons.RES_ACCEL:
              self.pedal_speed_kph = max(self.pedal_speed_kph, actual_kph) + speed_uom_kph
            else:
              self.pedal_speed_kph = max(self.pedal_speed_kph, actual_kph) + 5 * speed_uom_kph
            self.pedal_speed_kph = min(self.pedal_speed_kph, 270.0)

    elif CruiseButtons.is_decel(state):
      be.type = ButtonType.decelCruise
      if be.pressed:
        if self._is_speed_spoof_echo(no_pedal_acc, curr_time_ms):
          be.type = ButtonType.unknown
        else:
          self.last_stalk_non_cancel_ms = curr_time_ms
          if (use_pedal or no_pedal_acc) and self.enableLongControl:
            speed_uom_kph = CV.MPH_TO_KPH if speed_units == "MPH" else 1.0
            if state == CruiseButtons.DECEL_SET:
              self.pedal_speed_kph -= speed_uom_kph
            else:
              self.pedal_speed_kph -= 5 * speed_uom_kph
            self.pedal_speed_kph = max(self.pedal_speed_kph, 0.0)

    else:
      be.type = ButtonType.unknown

    return be

  def _is_speed_spoof_echo(self, no_pedal_acc, curr_time_ms):
    """A speed press arriving just after a no-pedal ACC spoof TX is our own echo.

    A real human press inside the window is also swallowed -- acceptable: the
    window is short and the driver's next press lands normally.
    """
    return no_pedal_acc and (curr_time_ms - self.preap_last_speed_spoof_ms) < SPOOF_ECHO_WINDOW_MS

  @staticmethod
  def _capture_target_speed(v_ego, speed_units):
    speed_uom_kph = CV.MPH_TO_KPH if speed_units == "MPH" else 1.0
    current_speed_kph = int(v_ego * CV.MS_TO_KPH / speed_uom_kph + 0.5) * speed_uom_kph
    return max(current_speed_kph, 0.0)
