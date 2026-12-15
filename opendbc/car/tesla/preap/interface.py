import numpy as np

from opendbc.car import get_safety_config, structs
from opendbc.car.carlog import carlog
from opendbc.car.tesla.preap.nap_conf import nap_conf

# Safety param flags matching tesla_preap.h (renumbered — LONG_CONTROL removed as dead code)
PREAP_FLAG_ENABLE_PEDAL = 1
PREAP_FLAG_RADAR_EMULATION = 2
PREAP_FLAG_NO_PEDAL_ACC = 8
from opendbc.car.tesla.preap.constants import (
  ACCEL_PREAP_BP, ACCEL_PREAP_PROFILES,
  PEDAL_LONG_K_BP, PEDAL_LONG_KP_V, PEDAL_LONG_KI_V,
)

try:
  from openpilot.common.params import Params as _Params
  _params = _Params()
except ImportError:
  _params = None


def get_preap_accel_limits(current_speed):
  personality = 1
  if _params is not None:
    try:
      personality = int(_params.get("LongitudinalPersonality", return_default=True))
    except (TypeError, ValueError):
      pass
  profile = ACCEL_PREAP_PROFILES.get(personality, ACCEL_PREAP_PROFILES[1])
  a_max = float(np.interp(current_speed, ACCEL_PREAP_BP, profile))
  return -1.5, a_max


def get_preap_params(ret, fingerprint):
  # Build safety param flags for the standalone Pre-AP safety mode
  flags = 0
  use_pedal = nap_conf.use_pedal
  # No-pedal ACC modulates the stock CC set speed via stalk spoof -- it is a
  # no-pedal mode. A pedal enabled in settings always takes precedence.
  no_pedal_acc = nap_conf.no_pedal_acc and not use_pedal
  radar_enabled = nap_conf.radar_enabled
  carlog.info("Pre-AP fingerprint: use_pedal=%s no_pedal_acc=%s radar_enabled=%s", use_pedal, no_pedal_acc, radar_enabled)

  if use_pedal:
    flags |= PREAP_FLAG_ENABLE_PEDAL
  if radar_enabled:
    flags |= PREAP_FLAG_RADAR_EMULATION
  if no_pedal_acc:
    flags |= PREAP_FLAG_NO_PEDAL_ACC

  ret.safetyConfigs = [
    get_safety_config(structs.CarParams.SafetyModel.teslaPreap, int(flags)),
  ]
  ret.radarUnavailable = not radar_enabled
  ret.steerControlType = structs.CarParams.SteerControlType.angle
  # Claim longitudinal control with a Comma Pedal installed, or in no-pedal
  # ACC mode where the planner's accel request drives stock-CC set-speed
  # nudges (see preap/no_pedal_acc.py). With neither, stock Tesla CC owns the
  # speed via the stalk-spoof engage/cancel in carcontroller.py, so op-long
  # would just run a planner whose output is silently discarded.
  ret.openpilotLongitudinalControl = use_pedal or no_pedal_acc
  ret.pcmCruise = not ret.openpilotLongitudinalControl

  if use_pedal:
    # Upstream longcontrol is now ki-only with a fixed 1:1 a_target feedforward
    # (kp and kf are deprecated), which is what pre-AP always ran: kp=0, kf=1.
    ret.longitudinalTuning.kiBP = PEDAL_LONG_K_BP
    ret.longitudinalTuning.kiV = PEDAL_LONG_KI_V
    ret.longitudinalActuatorDelay = 0.4
  elif no_pedal_acc:
    # Default zero-ki tuning: LongControl passes a_target through as pure
    # feedforward, which is exactly what no-pedal ACC consumes. The DI takes
    # on the order of a second to act on a spoofed set-speed step.
    ret.longitudinalActuatorDelay = 0.8

  # Legacy Model S steering and physical params
  ret.steerLimitTimer = 0.4
  ret.steerActuatorDelay = 0.1
  ret.steerAtStandstill = True
  ret.alphaLongitudinalAvailable = False

  # Pre-AP Model S is physically the same platform as HW1/HW2/HW3 Model S.
  # Vehicle params (mass=2100, wheelbase=2.960, steerRatio=15.0, and
  # centerToFrontRatio=0.54 for RWD) come from CarSpecs in values.py — do NOT
  # override them here. Mass would double-count STD_CARGO_KG (the framework adds
  # it automatically), and centerToFront is derived from centerToFrontRatio.
  # Confirmed by Lukas (xnor-tech): identical to HW3.

  return ret
