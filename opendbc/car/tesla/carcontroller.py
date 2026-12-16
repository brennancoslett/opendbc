import numpy as np
from opendbc.can import CANPacker
from opendbc.car import Bus
from opendbc.car.lateral import apply_steer_angle_limits_vm
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.tesla.teslacan import TeslaCAN
from opendbc.car.tesla.teslacan_legacy import TeslaCANRaven
from opendbc.car.tesla.values import CarControllerParams, CANBUS, LEGACY_CARS, CAR, CruiseButtons
from opendbc.car.vehicle_model import VehicleModel
from opendbc.car.tesla.preap.carcontroller import PreAPLongController, init_preap_can
from opendbc.car.tesla.preap.nap_conf import nap_conf
from opendbc.car.tesla.preap.stock_cc_spoofer import StockCCSpoofer
from opendbc.car.tesla.preap.no_pedal_acc import NoPedalACCController


def get_safety_CP():
  # We use the TESLA_MODEL_Y platform for lateral limiting to match safety
  from opendbc.car.tesla.interface import CarInterface
  return CarInterface.get_non_essential_params("TESLA_MODEL_Y")


# No-pedal ACC: how long the DI may sit out of ENABLED, with nothing of ours in
# flight to bring it back, before longitudinal is dropped. Long enough to ride
# out a DI_state gap and our own cancel/re-engage flicker; short enough that a
# CC the DI dropped doesn't leave openpilot showing an engaged speed control.
DI_LOST_FRAMES = 150  # 1.5 s at 100 Hz


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.apply_angle_last = 0
    self.packer = CANPacker(dbc_names[Bus.party])
    self.tesla_can = TeslaCAN(CP, self.packer)

    # Vehicle model used for lateral limiting
    self.VM = VehicleModel(get_safety_CP())

    if CP.carFingerprint in LEGACY_CARS:
      if CP.carFingerprint in (CAR.TESLA_MODEL_S_HW1, CAR.TESLA_MODEL_X_HW1, CAR.TESLA_MODEL_S_PREAP):
        CANBUS.powertrain = CANBUS.party
        CANBUS.autopilot_powertrain = CANBUS.autopilot_party

      self.packers = {CANBUS.party: CANPacker(dbc_names[Bus.party]), CANBUS.powertrain: CANPacker(dbc_names[Bus.pt])}

      if CP.carFingerprint == CAR.TESLA_MODEL_S_PREAP:
        self.preap_long = PreAPLongController()
        self.stock_cc = StockCCSpoofer()
        self.no_pedal_acc = NoPedalACCController()
        # frames the DI has been out of ENABLED while no-pedal ACC holds long
        self.di_lost_frames = 0
        self.tesla_can = init_preap_can(dbc_names, self.packers)
        self.radar_vin_idx = 0
      else:
        self.tesla_can = TeslaCANRaven(self.packers)

      from opendbc.car.tesla.interface import CarInterface
      self.VM = VehicleModel(CarInterface.get_non_essential_params("TESLA_MODEL_S_HW3"))

  def _sync_stock_cc_long(self, CS):
    engagement = getattr(CS, "engagement", None)
    if engagement is None:
      return
    if self.stock_cc.engage_failed:
      engagement.handle_stock_cc_lost("engage failed")
    holding_long = getattr(CS, "cruiseEnabled", False) and getattr(CS, "enableLongControl", False)
    di_running = getattr(CS, "di_cruise_state", "OFF") in ("ENABLED", "OVERRIDE")
    if holding_long and not di_running and self.stock_cc.cc_engage_phase == 0 and not self.stock_cc.cancel_pending:
      self.di_lost_frames += 1
    else:
      self.di_lost_frames = 0
    if self.CP.openpilotLongitudinalControl and self.di_lost_frames >= DI_LOST_FRAMES:
      engagement.handle_stock_cc_lost("DI %s" % getattr(CS, "di_cruise_state", "OFF"))
      self.di_lost_frames = 0
    # Keep the controller-facing bridge coherent this frame; CarState refreshes
    # these from the engagement FSM again on its next update.
    CS.enableLongControl = engagement.enableLongControl
    CS.enableJustCC = engagement.enableJustCC
    CS.pedal_speed_kph = engagement.pedal_speed_kph
    CS.longCtrlEvent = engagement.longCtrlEvent

  def update(self, CC, CS, now_nanos):
    if self.CP.carFingerprint == CAR.TESLA_MODEL_S_PREAP:
      return self._update_preap(CC, CS, now_nanos)

    actuators = CC.actuators
    can_sends = []

    # Tesla EPS enforces disabling steering on heavy lateral override force.
    lat_active = CC.latActive and CS.hands_on_level < 3

    if self.frame % 2 == 0:
      self.apply_angle_last = apply_steer_angle_limits_vm(actuators.steeringAngleDeg, self.apply_angle_last, CS.out.vEgoRaw, CS.out.steeringAngleDeg,
                                                          lat_active, CarControllerParams, self.VM)
      if self.CP.carFingerprint in LEGACY_CARS:
        cntr = (self.frame // 2) % 16
        can_sends.append(self.tesla_can.create_steering_control(cntr, self.apply_angle_last, lat_active))
      else:
        can_sends.append(self.tesla_can.create_steering_control(self.apply_angle_last, lat_active))

    if self.frame % 10 == 0:
      if self.CP.carFingerprint in LEGACY_CARS and self.CP.carFingerprint not in (CAR.TESLA_MODEL_S_HW1, CAR.TESLA_MODEL_X_HW1):
        cntr = (self.frame // 10) % 16
        can_sends.append(self.tesla_can.create_steering_allowed(cntr))
      elif self.CP.carFingerprint not in LEGACY_CARS:
        can_sends.append(self.tesla_can.create_steering_allowed())

    # Longitudinal control
    if self.CP.openpilotLongitudinalControl:
      if self.frame % 4 == 0:
        state = 13 if CC.cruiseControl.cancel else 4  # ACC_ON / ACC_CANCEL_GENERIC_SILENT
        accel = float(np.clip(actuators.accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))
        cntr = (self.frame // 4) % 8
        can_sends.append(self.tesla_can.create_longitudinal_command(state, accel, cntr, CS.out.vEgo, CC.longActive))
    else:
      if CC.cruiseControl.cancel:
        cntr = (CS.das_control["DAS_controlCounter"] + 1) % 8
        can_sends.append(self.tesla_can.create_longitudinal_command(13, 0, cntr, CS.out.vEgo, False))

    # TODO: HUD control
    new_actuators = actuators.as_builder()
    new_actuators.steeringAngleDeg = self.apply_angle_last

    self.frame += 1
    return new_actuators, can_sends

  def _update_preap(self, CC, CS, now_nanos):
    actuators = CC.actuators
    can_sends = []

    lat_active = CC.latActive and CS.hands_on_level < 3

    if self.frame % 2 == 0:
      self.apply_angle_last = apply_steer_angle_limits_vm(actuators.steeringAngleDeg, self.apply_angle_last, CS.out.vEgoRaw, CS.out.steeringAngleDeg,
                                                          lat_active, CarControllerParams, self.VM)
      cntr = (self.frame // 2) % 16
      can_sends.append(self.tesla_can.create_steering_control(cntr, self.apply_angle_last, lat_active))
      can_sends.append(self.tesla_can.create_epas_control(cntr, 1))

    # Reset pccEvent each tick so it expresses one-frame edge events. Without
    # this, the previous frame's value sticks (preap_long resets it, but only
    # runs in pedal mode), and the teslaCC{Engaged,Disengaged} alert
    # re-triggers indefinitely instead of fading after its 0.8s duration.
    CS.pccEvent = None

    # Pedal-mode longitudinal control. Runs only when op-long is on
    # (i.e. Comma Pedal present). May write CS.preap_cc_cancel_needed when
    # pedal mode wants to drop a running stock CC — consumed by stock_cc below.
    if self.CP.openpilotLongitudinalControl:
      can_sends.extend(self.preap_long.update(CC, CS, self.frame, self.tesla_can, CANBUS.party, now_nanos))

    # No-pedal ACC: translate the planner's accel request into stock-CC
    # set-speed button decisions and transmit them. Reaching here already means
    # the mode is on: openpilotLongitudinalControl is only claimed for no-pedal
    # ACC or the pedal (see preap/interface.py), and the pedal owns longitudinal
    # when it is enabled. The pedal controller above requests no authority in
    # this mode, so a fitted pedal passes the driver's own pedal through.
    if self.CP.openpilotLongitudinalControl and not nap_conf.use_pedal:
      vacc_button = self.no_pedal_acc.update(CC, CS, self.frame)
      if vacc_button is not None:
        if vacc_button == CruiseButtons.CANCEL:
          CS.preap_cc_cancel_needed = True
          if self.no_pedal_acc.brake_handoff_edge:
            # Distinct "ACC can't slow -- you brake" chime at the decision moment
            # (~200 ms before the DI actually drops). Set here, not in stock_cc,
            # so it only fires when the cancel is really transmitted. Whether it
            # sounds is the driver's choice (NAPNoPedalACCBrakeChime, checked
            # in openpilot's car events); the edge itself is always logged.
            CS.pccEvent = "noPedalAccBrakeHandoff"
        else:
          self.stock_cc.request_button(vacc_button)

    # Stock-CC stalk spoofs (CANCEL / SET_ACCEL). Independent of op-long —
    # the engagement FSM publishes its intent through CarState flags and the
    # spoofer is the only TX path for 0x45 STW_ACTN_RQ frames.
    can_sends.extend(self.stock_cc.update(CS, self.frame, self.tesla_can, CANBUS.party))
    if self.stock_cc.pcc_event:
      CS.pccEvent = self.stock_cc.pcc_event

    # Without a pedal the stock CC is the speed control: keep the FSM's
    # longitudinal intent in step with whether it is actually running.
    if not nap_conf.use_pedal:
      self._sync_stock_cc_long(CS)

    # Tinkla 0.6.6 donor contract: stream VIN/position/EPAS on 0x560
    # when radar is on. Empty VIN is 17 spaces (this-car passthrough);
    # position and EPAS still apply. Panda stays silent until all three
    # fragments arrive, so 10 Hz keeps that pause around 300 ms.
    if nap_conf.radar_enabled and self.frame % 10 == 0:
      can_sends.append(self.tesla_can.create_radar_vin_msg(
        self.radar_vin_idx, nap_conf.radar_donor_vin, True,
        nap_conf.radar_position, nap_conf.radar_epas_type,
      ))
      self.radar_vin_idx = (self.radar_vin_idx + 1) % 3

    # Turn-signal drive: keep the indicator flashing during the lane-change
    # arming window and maneuver. controlsd sets CC.leftBlinker/rightBlinker
    # whenever laneChangeState != off, and clears them when it returns to off
    # (so the blinker stops automatically when the maneuver completes).
    # turn: 0=none, 1=left, 2=right. Pre-AP has no AP ECU, so openpilot is the
    # sole source of DAS_bodyControls.
    if self.frame % 10 == 0:
      turn = int(CC.rightBlinker) * 2 + int(CC.leftBlinker)
      cntr = (self.frame // 10) % 16
      can_sends.append(self.tesla_can.create_body_controls_message(turn, 0, CANBUS.party, cntr))

    new_actuators = actuators.as_builder()
    new_actuators.steeringAngleDeg = self.apply_angle_last

    self.frame += 1
    return new_actuators, can_sends
