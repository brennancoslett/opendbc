import copy
import math
import time

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.carlog import carlog
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.tesla.values import DBC, CANBUS, GEAR_MAP, STEER_THRESHOLD
from opendbc.car.tesla.preap.nap_params import NAPParamKeys
from opendbc.car.tesla.preap.nap_conf import nap_conf, PEDAL_DI_PRESSED
from opendbc.car.tesla.pedal.controller import get_zero_torque

try:
  from openpilot.common.params import Params as _NAPParams
  _nap_params = _NAPParams()
except ImportError:
  _nap_params = None

# Pre-AP door signal names from GTW_carState
_DOORS = ("DOOR_STATE_FL", "DOOR_STATE_FR", "DOOR_STATE_RL", "DOOR_STATE_RR", "DOOR_STATE_FrontTrunk", "BOOT_STATE")
HANDS_ON_DISENGAGE_LEVEL = 2

# Driver-override detection during stock CC (DI ENABLED). DI_pedalPos is
# CC-authored while the DI holds cruise (confirmed 2026-07-14 drive 4: 100%
# of 31,580 ENABLED frames on a foot-off-attempt drive read pedal-pressed),
# so a raw threshold on DI_pedalPos can't tell a driver press from the DI's
# own throttle blend. The DI never reports its OVERRIDE cruise state on this
# car, so the only other override tell is vEgo pulling meaningfully above
# the held set speed -- the DI's own control never commands past its set.
# Fresh set-speed changes (stalk step, or a no-pedal ACC spoof) cause a few
# seconds of legitimate vEgo-above-set lag while the car decelerates to the
# new number, with a nonzero pedal reading from the same blend -- that
# produced two false 3s "override" runs on drive 4 exactly on the frame the
# set changed. Validated against known ground truth (drive 2, ~3 real
# overrides driven; drive 4, foot-off, expect none): gating on a grace
# period after any DI_cruiseSet change leaves 3 isolated blips on drive 2
# and zero on drive 4.
OVERRIDE_SPEED_MARGIN_MPH = 2.0
OVERRIDE_SET_CHANGE_GRACE_MS = 3000


def _current_time_millis():
  return int(round(time.time() * 1000))


def update_preap(cs, can_parsers):
  cp_ap_party = can_parsers[Bus.ap_party]
  cp_pt = can_parsers[Bus.pt]
  cp_chassis = can_parsers[Bus.chassis]
  ret = structs.CarState()

  # Vehicle speed
  ret.vEgoRaw = cp_chassis.vl["ESP_B"]["ESP_vehicleSpeed"] * CV.KPH_TO_MS
  ret.vEgo, ret.aEgo = cs.update_speed_kf(ret.vEgoRaw)
  curr_time_ms = _current_time_millis()
  use_pedal = nap_conf.use_pedal
  no_pedal_acc = nap_conf.no_pedal_acc and not use_pedal

  pedal_pos = cp_pt.vl["DI_torque1"]["DI_pedalPos"]

  # Brake pedal
  di_brake_pressed = cp_chassis.vl["DI_torque2"]["DI_brakePedal"] == 1
  brake_message_pressed = cp_chassis.vl["BrakeMessage"]["driverBrakeStatus"] == 2
  cs.real_brake_pressed = di_brake_pressed or brake_message_pressed
  ret.brakePressed = cs.real_brake_pressed

  # Steering wheel
  epas_status = cp_chassis.vl["EPAS_sysStatus"]
  cs.hands_on_level = epas_status["EPAS_handsOnLevel"]
  ret.steeringAngleDeg = -epas_status["EPAS_internalSAS"]
  ret.steeringRateDeg = -cp_chassis.vl["STW_ANGLHP_STAT"]["StW_AnglHP_Spd"]
  ret.steeringTorque = -epas_status["EPAS_torsionBarTorque"]
  ret.steeringPressed = cs.update_steering_pressed(abs(ret.steeringTorque) > STEER_THRESHOLD, 5)

  eac_status = cs.can_defines["EPAS_sysStatus"]["EPAS_eacStatus"].get(int(epas_status["EPAS_eacStatus"]), None)
  ret.steerFaultPermanent = eac_status == "EAC_FAULT"
  # EAC_INHIBITED is the normal Pre-AP idle state (no AP ECU), not a real fault.
  # Mapping it to steerFaultTemporary would deadlock: latActive stays False, so the EPS
  # never transitions to AVAILABLE/ACTIVE.
  ret.steerFaultTemporary = False

  eac_error_code = cs.can_defines["EPAS_sysStatus"]["EPAS_eacErrorCode"].get(int(epas_status["EPAS_eacErrorCode"]), None)
  # Disengage on hands-on override OR EPAS actively rejecting steering commands.
  # Error codes 6/7/8/9 = EPAS request validators rejected angle/rate/safety.
  # All indicate the EPAS stopped steering — driver must be notified immediately.
  epas_rejecting = eac_status == "EAC_INHIBITED" and eac_error_code in (
    "EAC_ERROR_HIGH_ANGLE_REQ", "EAC_ERROR_HIGH_ANGLE_RATE_REQ",
    "EAC_ERROR_HIGH_ANGLE_SAFETY", "EAC_ERROR_HIGH_ANGLE_RATE_SAFETY",
  )
  ret.steeringDisengage = cs.hands_on_level >= HANDS_ON_DISENGAGE_LEVEL or epas_rejecting
  cs.engagement.handle_steering_disengage(ret.steeringDisengage)

  # Cruise state
  cruise_state = cs.can_defines["DI_state"]["DI_cruiseState"].get(int(cp_chassis.vl["DI_state"]["DI_cruiseState"]), None)
  cs.di_cruise_state = cruise_state or "OFF"
  speed_units = cs.can_defines["DI_state"]["DI_speedUnits"].get(int(cp_chassis.vl["DI_state"]["DI_speedUnits"]), None)

  ret.cruiseState.available = True

  if speed_units is not None:
    cs.speed_units = speed_units

  digital_speed = cp_chassis.vl["DI_state"]["DI_digitalSpeed"]
  if speed_units == "KPH":
    ret.vEgoCluster = digital_speed * CV.KPH_TO_MS
  elif speed_units == "MPH":
    ret.vEgoCluster = digital_speed * CV.MPH_TO_MS

  # Actual stock-CC set speed from the DI, in display units (no-pedal ACC
  # modulates this via spoofed stalk presses and needs the read-back). Bits
  # 48-55 carry the cruise set speed on pre-AP firmware (see the DI_state
  # field swap in tesla_preap.dbc).
  di_cruise_set = cp_chassis.vl["DI_state"]["DI_cruiseSet"]
  cs.v_cruise_actual_kph = di_cruise_set * CV.MPH_TO_KPH if cs.speed_units == "MPH" else di_cruise_set

  if di_cruise_set != cs.prev_di_cruise_set_raw:
    cs.last_cruise_set_change_ms = curr_time_ms
    cs.prev_di_cruise_set_raw = di_cruise_set

  # Gas pedal. DI_pedalPos is the driver's accelerator only while the DI
  # isn't holding stock CC itself: during ENABLED it's CC-authored (see
  # OVERRIDE_SPEED_MARGIN_MPH above), so a driver override there is detected
  # instead by vEgo pulling above the held set speed, outside the grace
  # window after a set-speed change. With the pedal fitted, the pedal's own
  # reading replaces this further down.
  pedal_threshold_pressed = pedal_pos > PEDAL_DI_PRESSED
  if cs.di_cruise_state == "ENABLED" and not use_pedal:
    vego_mph = ret.vEgo * CV.MS_TO_MPH
    set_mph = cs.v_cruise_actual_kph * CV.KPH_TO_MPH
    set_change_recent = (curr_time_ms - cs.last_cruise_set_change_ms) < OVERRIDE_SET_CHANGE_GRACE_MS
    ret.gasPressed = (
      pedal_threshold_pressed
      and vego_mph > (set_mph + OVERRIDE_SPEED_MARGIN_MPH)
      and not set_change_recent
    )
  else:
    ret.gasPressed = pedal_threshold_pressed

  # DI cruise transitions, with the raw pedal signal -- cheap, and the record
  # that settled the pedal semantics and the DI_state field swap.
  if cs.di_cruise_state != cs.prev_di_cruise_state:
    carlog.warning("PreAP DI cruise %s -> %s | DI_pedalPos=%.1f gasPressed=%s no_pedal_acc=%s",
                   cs.prev_di_cruise_state, cs.di_cruise_state,
                   pedal_pos, ret.gasPressed, no_pedal_acc)
    cs.prev_di_cruise_state = cs.di_cruise_state

  ret.cruiseState.standstill = False
  ret.standstill = cruise_state == "STANDSTILL"
  ret.accFaulted = cruise_state == "FAULT"

  # Gear
  ret.gearShifter = GEAR_MAP[cs.can_defines["DI_torque2"]["DI_gear"].get(int(cp_chassis.vl["DI_torque2"]["DI_gear"]), "DI_GEAR_INVALID")]

  # Doors
  ret.doorOpen = any((cs.can_defines["GTW_carState"][door].get(int(cp_chassis.vl["GTW_carState"][door]), "OPEN") == "OPEN") for door in _DOORS)

  # Blinkers
  ret.leftBlinker = cp_chassis.vl["GTW_carState"]["BC_indicatorLStatus"] == 1
  ret.rightBlinker = cp_chassis.vl["GTW_carState"]["BC_indicatorRStatus"] == 1

  # Seatbelt — SDM1 (0x201) collides with Comma Pedal, hardcode for now
  ret.seatbeltUnlatched = False

  # AEB/LKAS — Pre-AP has no DAS ECU
  ret.stockAeb = False
  ret.stockLkas = False

  # Buttons + engagement FSM
  cs.prev_cruise_buttons = cs.cruise_buttons
  cs.cruise_buttons = int(cp_chassis.vl["STW_ACTN_RQ"]["SpdCtrlLvr_Stat"])
  cs.msg_stw_actn_req = copy.copy(cp_chassis.vl["STW_ACTN_RQ"])

  # Follow distance dial. Only a move of the dial overrides the NAP setting:
  # the first reading after start is the baseline. Before the first
  # STW_ACTN_RQ frame the parser reads 0 (= ACC_DIST_1), so frames not yet
  # seen are skipped, or every start would reset the setting to 1.
  if _nap_params is not None and cp_chassis.ts_nanos["STW_ACTN_RQ"]["DTR_Dist_Rq"] != 0:
    dtr_dist = int(cp_chassis.vl["STW_ACTN_RQ"]["DTR_Dist_Rq"])
    if dtr_dist != 255:  # 255 = SNA, as on cars without a distance dial
      stalk_follow = min((dtr_dist // 33) + 1, 7)
      if cs.prev_stalk_follow is not None and stalk_follow != cs.prev_stalk_follow:
        _nap_params.put(NAPParamKeys.FOLLOW_DISTANCE, stalk_follow)
      cs.prev_stalk_follow = stalk_follow

  # Map speed limit from the MCU. Debounced here every frame so a stalk pull
  # reads an already-settled value instead of whatever arrived last.
  cs.map_speed.update(cp_chassis.vl["UI_gpsVehicleSpeed"]["UI_mppSpeedLimit"],
                      cp_chassis.ts_nanos["UI_gpsVehicleSpeed"]["UI_mppSpeedLimit"],
                      curr_time_ms, ret.vEgo)
  map_speed_target_kph = cs.map_speed.target_kph(cs.speed_units, nap_conf.map_speed_offset,
                                                 curr_time_ms)

  pedal_factor = float(nap_conf.pedal_factor)
  pedal_transform_valid = math.isfinite(pedal_factor) and abs(pedal_factor) > 1e-6
  pedal_long_allowed = use_pedal and pedal_transform_valid
  long_control_allowed = (not use_pedal) or pedal_transform_valid

  # Polled, not read per frame: the setting applies live, a second late at most.
  if curr_time_ms - getattr(cs, "auto_resume_read_ms", -10000) >= 1000:
    cs.auto_resume_read_ms = curr_time_ms
    cs.auto_resume = bool(nap_conf.auto_resume)

  button_events = cs.engagement.process_buttons(
    cs.cruise_buttons, cs.prev_cruise_buttons, curr_time_ms,
    ret.vEgo, cs.speed_units, use_pedal, pedal_long_allowed,
    long_control_allowed, cs.real_brake_pressed, cs.di_cruise_state,
    map_speed_target_kph, no_pedal_acc=no_pedal_acc,
    auto_resume=getattr(cs, "auto_resume", False))
  # Suppress brakePressed so generic brake-disengage path doesn't kill lateral
  ret.brakePressed = False
  ret.buttonEvents = button_events

  # The lamp stays latched while openpilot drives it. Publish the physical
  # lever level so modeld can reliably detect new taps from conflated carState.
  turn_lever = int(cp_chassis.vl["STW_ACTN_RQ"]["TurnIndLvr_Stat"])
  ret.turnSignalStalkState = 0 if turn_lever == 3 else turn_lever

  can_engage = cs.engagement.check_can_engage(ret.doorOpen, ret.gearShifter, ret.seatbeltUnlatched)
  ret.cruiseState.enabled = cs.engagement.cruiseEnabled and can_engage

  # Bridge engagement state for carcontroller
  cs.cruiseEnabled = cs.engagement.cruiseEnabled
  cs.enableLongControl = cs.engagement.enableLongControl
  cs.enableJustCC = cs.engagement.enableJustCC
  cs.pedal_speed_kph = cs.engagement.pedal_speed_kph
  cs.longCtrlEvent = cs.engagement.longCtrlEvent

  # Set speed, from this frame's engagement state. It used to be read before
  # process_buttons, so a stalk pull's new target reached cruiseState.speed a
  # frame late -- and the map-speed alert, built from the frame that raises it,
  # read the old value: "Max Set to 28 mph" with the max at 45 (drive
  # 00000158--229efd30fd 37.79 s), "31" with it at 40 (00000157 163.7 s).
  if cs.enableLongControl and (use_pedal or no_pedal_acc):
    # Software-owned set speed: pedal target, or the no-pedal ACC ceiling.
    # card.py's Pre-AP software-cruise path reads this back as vCruise.
    ret.cruiseState.speed = cs.pedal_speed_kph * CV.KPH_TO_MS
  # Bits 48-55 are the stock-CC set speed, so this no longer has to borrow the
  # cluster speed as a stand-in for it.
  elif speed_units == "KPH":
    ret.cruiseState.speed = max(di_cruise_set * CV.KPH_TO_MS, 1e-3)
  elif speed_units == "MPH":
    ret.cruiseState.speed = max(di_cruise_set * CV.MPH_TO_MS, 1e-3)

  # cruiseState.speed is the control target and follows every step of the stalk
  # FSM immediately. What the driver reads must not: one burst walks through
  # provisional states -- the first pull drops longitudinal so the set speed
  # falls back to the stock-CC value, the second re-targets to the current
  # speed, a third resumes the remembered one -- which puts three different
  # numbers in the MAX box inside 400 ms. Hold the displayed value until the
  # burst settles. Only the cluster field is held, so the planner still gets
  # each resolved target with no delay.
  if use_pedal and cs.engagement.stalk_burst_active(curr_time_ms) and cs.display_set_speed > 0.0:
    ret.cruiseState.speedCluster = cs.display_set_speed
  else:
    cs.display_set_speed = ret.cruiseState.speed
    ret.cruiseState.speedCluster = ret.cruiseState.speed
  cs.preap_cc_cancel_needed = cs.engagement.preap_cc_cancel_needed
  cs.preap_cc_engage_needed = cs.engagement.preap_cc_engage_needed

  # Comma Pedal parsing
  gas_sensor = cp_ap_party.vl.get("GAS_SENSOR", {})
  cs.pedal.update(gas_sensor, curr_time_ms)
  cs.pedal.update_torque(cp_pt.vl.get("DI_torque1", {}))

  cs.pedal_interceptor_value = cs.pedal.interceptor_value
  cs.pedal_timeout = cs.pedal.timeout

  if nap_conf.use_pedal:
    # The override threshold tracks the learned zero-torque position, so it is
    # resolved here where the speed the learner is keyed on is available.
    cs.pedal.update_gas_pressed(get_zero_torque().get(ret.vEgo))
    ret.gasPressed = cs.pedal.gas_pressed

  cs.das_control = None
  cs.cruise_enabled_prev = ret.cruiseState.enabled

  # Level state from the longitudinal controller: regen is near its limit and
  # sustained measured deceleration is not meeting the shaped request.
  ret.pedalMaxRegen = bool(getattr(cs, 'pedal_brake_required', False))
  ret.teslaCCEngaged = cs.pccEvent == "teslaCCEngaged"
  ret.teslaCCDisengaged = cs.pccEvent == "teslaCCDisengaged"
  ret.noPedalAccBrakeHandoff = cs.pccEvent == "noPedalAccBrakeHandoff"
  di_torque1 = cp_pt.vl["DI_torque1"]
  ret.regenPowerLimit = cs.regen_cap.update(curr_time_ms, di_torque1["DI_pedalPos"],
                                            di_torque1["DI_torqueMotor"], di_torque1["DI_motorRPM"])
  ret.teslaCCNotArmed = (
    not nap_conf.use_pedal
    and cs.cruiseEnabled
    and cs.enableLongControl
    and cs.di_cruise_state not in ("STANDBY", "ENABLED")
  )
  ret.enableLongControl = bool(cs.engagement.enableLongControl)
  ret.pedalLongActive = bool(getattr(cs, 'pedal_authority_active', False)) and nap_conf.use_pedal
  ret.pedalAuthorityRequested = bool(getattr(cs, 'pedal_authority_requested', False))
  ret.pedalAuthorityState = int(getattr(cs, 'pedal_authority_state', 0)) & 0xFF
  ret.pedalAuthorityAction = int(getattr(cs, 'pedal_authority_action', 0)) & 0xFF
  ret.pedalCommandCounter = int(getattr(cs, 'pedal_command_counter', 0)) & 0xFF
  ret.pedalFeedbackState = int(cs.pedal.interceptor_state) & 0xFF
  ret.pedalFeedbackCounter = int(cs.pedal.idx) & 0xFF
  ret.pedalFirstEnabledMonoTime = max(0, int(getattr(cs, 'pedal_first_enabled_mono_time', 0)))
  ret.vdasLimitedAccel = float(getattr(cs, 'vdas_limited_accel', 0.0))
  ret.pedalCommandDi = float(getattr(cs, 'pedal_command_di', 0.0))
  ret.pedalAuthorityFailed = bool(cs.engagement.pedal_unavailable)
  ret.mapSpeedLimit = cs.map_speed.limit_ms(cs.speed_units, curr_time_ms)
  # The readout's own view of the same signal: held across gaps, so it is not
  # the value anything is allowed to act on.
  ret.mapSpeedLimitDisplay = cs.map_speed.display_limit_ms(cs.speed_units, curr_time_ms)
  ret.mapSpeedLimitHeld = bool(cs.map_speed.display_held) and ret.mapSpeedLimitDisplay > 0.0
  ret.mapSpeedLimitRaw = cs.map_speed.raw_ms(cs.speed_units)
  ret.mapSpeedApplied = cs.engagement.map_speed_event == "mapSpeedApplied"
  ret.mapSpeedUnavailable = cs.engagement.map_speed_event == "mapSpeedUnavailable"

  return ret


def get_preap_can_parsers(CP):
  chassis_messages = [
    ("ESP_B", 0), ("BrakeMessage", 0), ("DI_state", 0), ("DI_torque2", 0),
    ("GTW_carState", 0), ("STW_ANGLHP_STAT", 0), ("EPAS_sysStatus", 0), ("STW_ACTN_RQ", 0),
    # Map speed limit. Unchecked (0 Hz) like the rest: the MCU can go quiet
    # without that being a reason to fault the whole chassis parser. Staleness
    # is handled in MapSpeedLimit instead.
    ("UI_gpsVehicleSpeed", 0),
  ]
  pt_messages = [("DI_torque1", 0), ("ESP_B", 0)]
  party_messages = [("ESP_B", 0)]

  pedal_bus = 0 if nap_conf.pedal_can_zero else 2
  # math.nan frequency = don't invalidate CAN health if pedal is absent
  pedal_messages = [("GAS_SENSOR", math.nan)]

  return {
    Bus.party: CANParser(DBC[CP.carFingerprint][Bus.party], party_messages, CANBUS.party),
    Bus.ap_party: CANParser(DBC[CP.carFingerprint][Bus.party], pedal_messages, pedal_bus),
    Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], pt_messages, CANBUS.party),
    Bus.ap_pt: CANParser(DBC[CP.carFingerprint][Bus.pt], [], CANBUS.party),
    Bus.chassis: CANParser(DBC[CP.carFingerprint][Bus.chassis], chassis_messages, CANBUS.party),
  }
