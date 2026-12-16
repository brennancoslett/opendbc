"""Measured regen power cap, and the deceleration it allows.

Regen on this car is power-limited, and the limit moves: a cold battery holds
it well below the usual ~60 kW until it warms up. The BMS frame that carries
the limit (BMS_powerAvailable) is not on the chassis bus the comma can see, but
the limit shows up directly in the drive inverter's own report. With the
accelerator fully released the DI regenerates as hard as it is allowed to, so
motor torque x motor speed in DI_torque1 *is* the cap at that moment.

On 2026-12-16 this read 27 kW at the start of a cold drive, rising to 29.5 kW
fifteen minutes later and 31-32 kW on the next drive, against "just above 30"
on the cluster's power meter (drives 00000157-00000159). Converted to a
deceleration with the coast-down losses below, it predicts the measured aEgo
at full lift within about 0.07 m/s^2 (5400 samples, 11-67 mph).
"""
import math

MASS_KG = 2100.0 + 136.0  # Pre-AP Model S plus openpilot's standard cargo
ROLL_COEFF = 0.010
AERO_K = 0.337  # N / (m/s)^2, 0.5 * rho * Cd * A for a Model S
GRAVITY = 9.81

# A reading counts only from a steady full lift: regen ramps in after the
# pedal comes up, and at low motor speed the DI is torque-limited rather than
# power-limited, which would read as a lower cap than the real one.
LIFT_PEDAL_MAX = 0.5  # % DI_pedalPos
MIN_MOTOR_RPM = 3000.0  # ~11 m/s
LIFT_SETTLE_MS = 1500
FILTER_K = 0.05  # per 10 ms frame: ~0.2 s time constant


class RegenCapEstimator:
  def __init__(self):
    self.cap_kw = 0.0  # 0 = not measured yet this drive
    self.lift_start_ms = None

  def update(self, curr_time_ms, pedal_pos, torque_motor_nm, motor_rpm):
    if not all(math.isfinite(x) for x in (pedal_pos, torque_motor_nm, motor_rpm)):
      self.lift_start_ms = None
      return self.cap_kw
    if pedal_pos > LIFT_PEDAL_MAX or motor_rpm < MIN_MOTOR_RPM:
      self.lift_start_ms = None
      return self.cap_kw
    if self.lift_start_ms is None:
      self.lift_start_ms = curr_time_ms
    if curr_time_ms - self.lift_start_ms < LIFT_SETTLE_MS:
      return self.cap_kw

    regen_kw = -torque_motor_nm * motor_rpm * 2.0 * math.pi / 60.0 / 1000.0
    if regen_kw <= 0.0:
      return self.cap_kw
    if self.cap_kw <= 0.0:
      self.cap_kw = regen_kw
    else:
      self.cap_kw += FILTER_K * (regen_kw - self.cap_kw)
    return self.cap_kw


def regen_decel_limit(v_ego, cap_kw):
  """Strongest deceleration (negative, m/s^2) regen at cap_kw gives at v_ego,
  coast-down losses included. None when the cap is unknown or the car is too
  slow for a power limit to mean anything."""
  if not (cap_kw > 0.0) or not math.isfinite(v_ego) or v_ego < 1.0:
    return None
  return -(cap_kw * 1000.0 / (MASS_KG * v_ego) + ROLL_COEFF * GRAVITY + AERO_K * v_ego ** 2 / MASS_KG)
