from dataclasses import dataclass, field
from enum import Enum, IntFlag
from opendbc.car import Bus, CarSpecs, DbcDict, PlatformConfig, Platforms
from opendbc.car.lateral import AngleSteeringLimitsVM
from opendbc.car.structs import CarParams, CarState
from opendbc.car.docs_definitions import CarDocs, CarFootnote, CarHarness, CarParts, Column
from opendbc.car.fw_query_definitions import FwQueryConfig, Request, StdQueries

Ecu = CarParams.Ecu


class Footnote(Enum):
  HW_TYPE = CarFootnote(
    "Model year 2019 can have HW2.5 or HW3, and model years 2023 and 2024 can have HW3 or HW4, depending on build date and factory. " +
    "To check which hardware type your vehicle has, look for " +
    "<b>Autopilot computer</b> under <b>Software -> Additional Vehicle Information</b> on your vehicle's touchscreen. </br></br>" +
    "See <a href=\"https://www.notateslaapp.com/news/2173/how-to-check-if-your-tesla-has-hardware-4-ai4-or-hardware-3\">this page</a> for more information.",
    Column.MODEL)

  SETUP = CarFootnote(
    "See more setup details for <a href=\"https://github.com/commaai/openpilot/wiki/tesla\" target=\"_blank\">Tesla</a>.",
    Column.MAKE, setup_note=True)


@dataclass
class TeslaCarDocsHW3(CarDocs):
  package: str = "All"
  car_parts: CarParts = field(default_factory=CarParts.common([CarHarness.tesla_a]))
  footnotes: list[Enum] = field(default_factory=lambda: [Footnote.HW_TYPE, Footnote.SETUP])


@dataclass
class TeslaCarDocsHW4(CarDocs):
  package: str = "All"
  car_parts: CarParts = field(default_factory=CarParts.common([CarHarness.tesla_b]))
  footnotes: list[Enum] = field(default_factory=lambda: [Footnote.HW_TYPE, Footnote.SETUP])


@dataclass
class TeslaPlatformConfig(PlatformConfig):
  dbc_dict: DbcDict = field(default_factory=lambda: {Bus.party: 'tesla_model3_party'})


# Model S center of mass, as a fraction of wheelbase back from the front axle
# (CarSpecs.centerToFrontRatio). RWD cars sit further rearward than dual-motor
# AWD cars. Model S platforms split by Autopilot hardware, not drivetrain, so
# each takes the drivetrain it predominantly shipped with.
MODEL_S_CENTER_TO_FRONT_AWD = 0.52
MODEL_S_CENTER_TO_FRONT_RWD = 0.54


class CAR(Platforms):
  TESLA_MODEL_3 = TeslaPlatformConfig(
    [
      TeslaCarDocsHW3("Tesla Model 3 (with HW2.5) 2019"),
      TeslaCarDocsHW3("Tesla Model 3 (with HW3) 2019-23"),
      TeslaCarDocsHW4("Tesla Model 3 (with HW4) 2024-25"),
    ],
    CarSpecs(wheelbase=2.875, steerRatio=12.0),
    {Bus.party: 'tesla_model3_party', Bus.radar: 'tesla_radar_continental_generated'},
  )
  TESLA_MODEL_Y = TeslaPlatformConfig(
    [
      TeslaCarDocsHW3("Tesla Model Y (with HW3) 2020-24"),
      TeslaCarDocsHW4("Tesla Model Y (with HW4) 2023-25"),
    ],
    CarSpecs(wheelbase=2.890, steerRatio=12.0),
    {Bus.party: 'tesla_model3_party', Bus.radar: 'tesla_radar_continental_generated'},
  )
  TESLA_MODEL_Y_JUNIPER = TeslaPlatformConfig(
    [
      TeslaCarDocsHW4("Tesla Model Y JUNIPER (with HW4) 2025-26"),
     ],
    CarSpecs(wheelbase=2.890, steerRatio=12.0),
  )
  TESLA_MODEL_X = TeslaPlatformConfig(
    [TeslaCarDocsHW4("Tesla Model X (with HW4) 2024")],
    CarSpecs(wheelbase=2.960, steerRatio=12.0),
  )
  TESLA_MODEL_X_HW1 = TeslaPlatformConfig(
    [CarDocs("Tesla Model X (with HW1) 2014-16", "All", car_parts=CarParts.common([CarHarness.tesla_model_x_hw1]))],
    CarSpecs(wheelbase=2.960, steerRatio=15.0),
    {
      Bus.chassis: 'tesla_can',
      Bus.party: 'tesla_can',
      Bus.pt: 'tesla_can',
      Bus.radar: 'tesla_radar_bosch_generated',
    },
  )
  TESLA_MODEL_S = TeslaPlatformConfig(
    [TeslaCarDocsHW4("Tesla Model S (with HW4) 2024")],
    CarSpecs(wheelbase=2.960, steerRatio=12.0, centerToFrontRatio=MODEL_S_CENTER_TO_FRONT_AWD),
  )
  TESLA_MODEL_S_HW1 = TeslaPlatformConfig(
    [CarDocs("Tesla Model S (with HW1) 2014-16", "All", car_parts=CarParts.common([CarHarness.tesla_model_s_hw1]))],
    # HW1 shipped both RWD and dual-motor; AWD is the majority.
    CarSpecs(wheelbase=2.960, steerRatio=15.0, centerToFrontRatio=MODEL_S_CENTER_TO_FRONT_AWD),
    {
      Bus.chassis: 'tesla_can',
      Bus.party: 'tesla_can',
      Bus.pt: 'tesla_can',
      Bus.radar: 'tesla_radar_bosch_generated',
    },
  )
  TESLA_MODEL_S_HW2 = TeslaPlatformConfig(
    [CarDocs("Tesla Model S (with HW2) 2017-19", "All", car_parts=CarParts.common([CarHarness.tesla_model_sx_hw2]))],
    # HW2 shipped both RWD and dual-motor; AWD is the majority.
    CarSpecs(wheelbase=2.960, steerRatio=15.0, centerToFrontRatio=MODEL_S_CENTER_TO_FRONT_AWD),
    {
      Bus.chassis: 'tesla_can',
      Bus.party: 'tesla_can',
      Bus.pt: 'tesla_powertrain',
      Bus.radar: 'tesla_radar_bosch_generated',
    },
  )
  TESLA_MODEL_S_HW3 = TeslaPlatformConfig(
    [CarDocs("Tesla Model S (with HW3) 2020-23", "All", car_parts=CarParts.common([CarHarness.tesla_model_sx_hw3]))],
    CarSpecs(wheelbase=2.960, steerRatio=15.0, centerToFrontRatio=MODEL_S_CENTER_TO_FRONT_AWD),
    {
      Bus.chassis: 'tesla_can',
      Bus.party: 'tesla_raven_party',
      Bus.pt: 'tesla_powertrain',
      Bus.radar: 'tesla_radar_continental_generated',
    },
  )
  TESLA_MODEL_S_PREAP = TeslaPlatformConfig(
    [CarDocs("Tesla Model S (Pre-AP) 2012-14", "All", car_parts=CarParts.common([CarHarness.tesla_model_s_hw1]))],
    # Dual-motor Model S arrived with AP1 hardware, so Pre-AP cars are RWD.
    CarSpecs(wheelbase=2.960, steerRatio=15.0, centerToFrontRatio=MODEL_S_CENTER_TO_FRONT_RWD),
    {
      Bus.chassis: 'tesla_preap',
      Bus.party: 'tesla_preap',
      Bus.pt: 'tesla_preap',
      Bus.radar: 'tesla_radar_bosch_generated',
    },
  )


FW_QUERY_CONFIG = FwQueryConfig(
  fw_version_regex=br".+,[EYX]\d?[A-Z]*\d{3}\.\d+(?:\.\d+)?",
  requests=[
    Request(
      [StdQueries.TESTER_PRESENT_REQUEST, StdQueries.SUPPLIER_SOFTWARE_VERSION_REQUEST],
      [StdQueries.TESTER_PRESENT_RESPONSE, StdQueries.SUPPLIER_SOFTWARE_VERSION_RESPONSE],
      bus=0,
    ),
    Request(
      [StdQueries.TESTER_PRESENT_REQUEST, StdQueries.UDS_VERSION_REQUEST],
      [StdQueries.TESTER_PRESENT_RESPONSE, StdQueries.UDS_VERSION_RESPONSE],
      rx_offset=0x08,
      bus=0,
    ),
    Request(
      [StdQueries.TESTER_PRESENT_REQUEST, StdQueries.MANUFACTURER_SOFTWARE_VERSION_REQUEST],
      [StdQueries.TESTER_PRESENT_RESPONSE, StdQueries.MANUFACTURER_SOFTWARE_VERSION_RESPONSE],
      rx_offset=0x08,
      bus=0,
    ),
  ]
)


class CANBUS:
  party = 0
  radar = 1
  autopilot_party = 2

  # only needed on raven
  powertrain = 4
  chassis = 5
  autopilot_powertrain = 6


GEAR_MAP = {
  "DI_GEAR_INVALID": CarState.GearShifter.unknown,
  "DI_GEAR_P": CarState.GearShifter.park,
  "DI_GEAR_R": CarState.GearShifter.reverse,
  "DI_GEAR_N": CarState.GearShifter.neutral,
  "DI_GEAR_D": CarState.GearShifter.drive,
  "DI_GEAR_SNA": CarState.GearShifter.unknown,
}


class CarControllerParams:
  ANGLE_LIMITS: AngleSteeringLimitsVM = AngleSteeringLimitsVM(
    # EPAS faults above this angle
    360,  # deg
    # limit angle rate to both prevent a fault and for low speed comfort (~12 mph rate down to 0 mph)
    MAX_ANGLE_RATE=5,  # deg/20ms frame, EPS faults at 12 at a standstill
  )

  STEER_STEP = 2  # Angle command is sent at 50 Hz
  ACCEL_MAX = 2.0    # m/s^2
  ACCEL_MIN = -3.48  # m/s^2
  JERK_LIMIT_MAX = 4.9  # m/s^3, ACC faults at 5.0
  JERK_LIMIT_MIN = -4.9  # m/s^3, ACC faults at 5.0


class TeslaLegacyParams(IntFlag):
  NO_SDM1 = 1


class TeslaSafetyFlags(IntFlag):
  LONG_CONTROL = 1
  FLAG_EXTERNAL_PANDA = 2
  FLAG_HW1 = 4
  FLAG_HW2 = 8
  FLAG_HW3 = 16
  FLAG_PREAP = 32
  FLAG_ENABLE_PEDAL = 64
  FLAG_RADAR_BEHIND_NOSECONE = 128
  FLAG_RADAR_EMULATION = 256

  # deprecated flags
  DAS_STEERING_3_BIT_DEPRECATED = 2


class TeslaFlags(IntFlag):
  LONG_CONTROL = 1
  MISSING_DAS_SETTINGS = 4

  # deprecated flags
  # old 2-bit FW is now dashcammed
  DAS_STEERING_3_BIT_DEPRECATED = 2


class CruiseButtons:
  """
  Cruise stalk button values from STW_ACTN_RQ.SpdCtrlLvr_Stat
  From DBC: VAL_ 69 SpdCtrlLvr_Stat 32 "DN_1ST" 16 "UP_1ST" 8 "DN_2ND" 4 "UP_2ND" 2 "RWD" 1 "FWD" 0 "IDLE"
  """
  IDLE = 0            # No input
  CANCEL = 1          # FWD - Push away from driver
  MAIN = 2            # RWD - Pull toward driver (engagement)
  SET_ACCEL = 16      # UP_1ST - First detent up; from STANDBY: sets cruise at current speed
  RES_ACCEL = 16      # UP_1ST - Alias; from ENABLED: +1 unit / resume at last speed
  RES_ACCEL_2ND = 4   # UP_2ND - Second detent up (faster)
  DECEL_SET = 32      # DN_1ST - First detent down
  DECEL_2ND = 8       # DN_2ND - Second detent down (faster)

  @classmethod
  def is_accel(cls, btn):
    return btn in (cls.RES_ACCEL, cls.RES_ACCEL_2ND)

  @classmethod
  def is_decel(cls, btn):
    return btn in (cls.DECEL_SET, cls.DECEL_2ND)


# Pull the cruise stalk twice in this many ms for a 'double pull'
# Matches Tinkla's PCC_module.py exactly
STALK_DOUBLE_PULL_MS = 750


DBC = CAR.create_dbc_map()

STEER_THRESHOLD = 1

LEGACY_CARS = (CAR.TESLA_MODEL_S_HW1, CAR.TESLA_MODEL_S_HW2, CAR.TESLA_MODEL_S_HW3, CAR.TESLA_MODEL_X_HW1, CAR.TESLA_MODEL_S_PREAP)
