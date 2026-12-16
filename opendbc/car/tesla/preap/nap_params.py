"""
NAP (NotAutopilot) Parameter Keys

Single source of truth for all NAP param key names used by
the UI settings panel and Tesla Pre-AP car code.

Storage: openpilot Params system (params_keys.h)
"""


class NAPParamKeys:
  # Longitudinal Control
  ADAPTIVE_ACCEL = "NAPAdaptiveAccel"
  PEDAL_ENABLED = "NAPPedalEnabled"
  NO_PEDAL_ACC = "NAPNoPedalACCEnabled"
  FOLLOW_DISTANCE = "NAPFollowDistance"
  AUTO_RESUME = "NAPAutoResume"
  # Not NAP-prefixed: the name sunnypilot uses for it. Read by the planner.
  DYNAMIC_EXPERIMENTAL = "DynamicExperimentalControl"
  # Pedal Hardware
  PEDAL_PROFILE = "NAPPedalProfile"
  PEDAL_CAN_BUS = "NAPPedalCanBus"
  PEDAL_CALIB_DONE = "NAPPedalCalibDone"
  PEDAL_CALIB_MIN = "NAPPedalCalibMin"
  PEDAL_CALIB_MAX = "NAPPedalCalibMax"
  PEDAL_CALIB_FACTOR = "NAPPedalCalibFactor"
  PEDAL_CALIB_ZERO = "NAPPedalCalibZero"

  # Radar
  RADAR_ENABLED = "NAPRadarEnabled"
  RADAR_HUD = "NAPRadarHud"
  RADAR_IGNORE_HW_FAIL = "NAPRadarIgnoreHwFail"
  RADAR_BEHIND_NOSECONE = "NAPRadarBehindNosecone"
  RADAR_OFFSET = "NAPRadarOffset"
  RADAR_UPSIDE_DOWN = "NAPRadarUpsideDown"
  RADAR_DONOR_VIN = "NAPRadarDonorVin"
  RADAR_EPAS_TYPE = "NAPRadarEpasType"
  RADAR_POSITION = "NAPRadarPosition"
  RADAR_READ_VIN = "NAPRadarReadVin"
  RADAR_VIN_READ_STATUS = "NAPRadarVinReadStatus"

  # iBooster / Braking
  IBOOSTER_ENABLED = "NAPiBoosterEnabled"
  BRAKE_FACTOR = "NAPBrakeFactor"

  # Display
  ALWAYS_SHOW_MAX_SPEED = "NAPAlwaysShowMaxSpeed"

  # Advanced
  FORCE_PRE_AP = "NAPForcePreAP"


# Default values matching params_keys.h declarations
DEFAULTS = {
  NAPParamKeys.ADAPTIVE_ACCEL: True,
  NAPParamKeys.PEDAL_ENABLED: False,
  NAPParamKeys.NO_PEDAL_ACC: False,
  NAPParamKeys.FOLLOW_DISTANCE: 1,
  NAPParamKeys.AUTO_RESUME: False,
  NAPParamKeys.DYNAMIC_EXPERIMENTAL: True,
  NAPParamKeys.PEDAL_PROFILE: 4,
  NAPParamKeys.PEDAL_CAN_BUS: 2,
  NAPParamKeys.PEDAL_CALIB_DONE: False,
  NAPParamKeys.PEDAL_CALIB_MIN: -3.0,
  NAPParamKeys.PEDAL_CALIB_MAX: 99.6,
  NAPParamKeys.PEDAL_CALIB_FACTOR: 1.0,
  NAPParamKeys.PEDAL_CALIB_ZERO: 0.0,
  NAPParamKeys.RADAR_ENABLED: False,
  NAPParamKeys.RADAR_HUD: False,
  NAPParamKeys.RADAR_IGNORE_HW_FAIL: False,
  NAPParamKeys.RADAR_BEHIND_NOSECONE: False,
  NAPParamKeys.RADAR_OFFSET: 0.0,
  NAPParamKeys.RADAR_UPSIDE_DOWN: False,
  NAPParamKeys.RADAR_DONOR_VIN: "",
  NAPParamKeys.RADAR_EPAS_TYPE: 0,
  NAPParamKeys.RADAR_POSITION: 0,
  NAPParamKeys.IBOOSTER_ENABLED: False,
  NAPParamKeys.BRAKE_FACTOR: 1.0,
  NAPParamKeys.ALWAYS_SHOW_MAX_SPEED: False,
  NAPParamKeys.FORCE_PRE_AP: False,
}
