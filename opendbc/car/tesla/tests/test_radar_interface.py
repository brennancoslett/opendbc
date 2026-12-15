from types import SimpleNamespace

import pytest

from opendbc.car.tesla import radar_interface as radar_interface_module
from opendbc.car.tesla.preap.radar_table_freeze import BoschTableFreezeWatch


BOSCH_POINT_A_ADDRESS = 0x310
BOSCH_POINT_B_ADDRESS = 0x311
BOSCH_TRIGGER_ADDRESS = 0x36E
MAX_TRACK_DISTANCE_DELTA_M = 10.0
MAX_TRACK_VELOCITY_DELTA_MPS = 10.0


class FakeRadarParser:
  def __init__(self):
    self.can_valid = True
    self.updated_addresses: set[int] = set()
    self.vl = {
      "TeslaRadarSguInfo": {
        "RADC_HWFail": 0,
        "RADC_SGUFail": 0,
        "RADC_SensorDirty": 0,
        "RADC_SGUInfoConsistBit": 0,
      },
      "TeslaRadarAlertMatrix": {"RADC_a001_ecuInternalPerf": 0},
    }
    for slot in range(32):
      self.vl[f"RadarPoint{slot}_A"] = _point_a(tracked=False)
      self.vl[f"RadarPoint{slot}_B"] = _point_b()

  def update(self, _can_msgs):
    return self.updated_addresses


def _point_a(*, tracked=True, d_rel=40.0, v_rel=-2.0):
  return {
    "Index": 0,
    "Tracked": tracked,
    "LongDist": d_rel,
    "LatDist": 0.5,
    "LongSpeed": v_rel,
    "LongAccel": 0.0,
    "ProbExist": 90.0,
    "Meas": 1,
  }


def _point_b():
  return {"Index2": 0, "LatSpeed": 0.0}


def _make_bosch_interface():
  radar = radar_interface_module.LegacyRadarInterface.__new__(radar_interface_module.LegacyRadarInterface)
  radar.CP = SimpleNamespace()
  radar.continental_radar = False
  radar.bosch_radar = True
  radar.num_points = 32
  radar.trigger_msg = BOSCH_TRIGGER_ADDRESS
  radar.radar_off_can = False
  radar.radar_offset = 0.0
  radar.radar_direction = 1
  radar.updated_messages = set()
  radar.track_id = 0
  radar.pts = {}
  if hasattr(radar_interface_module, "BoschTrackLifecycle"):
    radar.bosch_tracks = radar_interface_module.BoschTrackLifecycle()
  radar.table_freeze = BoschTableFreezeWatch(stable_cycles=3, min_points=4)
  radar.rcp = FakeRadarParser()
  return radar


def _run_cycle(radar, *, tracked=True, d_rel=40.0, v_rel=-2.0, slot_updated=True):
  radar.rcp.vl["RadarPoint0_A"] = _point_a(tracked=tracked, d_rel=d_rel, v_rel=v_rel)
  radar.rcp.vl["RadarPoint0_B"] = _point_b()
  radar.rcp.updated_addresses = {BOSCH_TRIGGER_ADDRESS}
  if slot_updated:
    radar.rcp.updated_addresses.update((BOSCH_POINT_A_ADDRESS, BOSCH_POINT_B_ADDRESS))
  return radar.update([])


def _run_frozen_table(radar):
  radar.rcp.updated_addresses = {BOSCH_TRIGGER_ADDRESS}
  for slot in range(4):
    addr = 0x310 + slot * 3
    radar.rcp.updated_addresses.update((addr, addr + 1))
  return radar.update([])


class TestBoschSlotLifecycle:
  def test_one_missing_frame_coasts_as_unmeasured(self):
    radar = _make_bosch_interface()
    first = _run_cycle(radar)

    coasted = _run_cycle(radar, slot_updated=False)

    assert len(coasted.points) == 1
    assert coasted.points[0].trackId == first.points[0].trackId
    assert coasted.points[0].deprecated.measured is False

  def test_two_invalid_frames_coast_then_third_expires(self):
    radar = _make_bosch_interface()
    _run_cycle(radar)

    first_coast = _run_cycle(radar, tracked=False)
    second_coast = _run_cycle(radar, tracked=False)
    expired = _run_cycle(radar, tracked=False)

    assert len(first_coast.points) == 1
    assert first_coast.points[0].deprecated.measured is False
    assert len(second_coast.points) == 1
    assert second_coast.points[0].deprecated.measured is False
    assert len(expired.points) == 0

  def test_plausible_return_preserves_identity(self):
    radar = _make_bosch_interface()
    first = _run_cycle(radar)
    _run_cycle(radar, tracked=False)

    returned = _run_cycle(radar, d_rel=39.5, v_rel=-2.5)

    assert len(returned.points) == 1
    assert returned.points[0].trackId == first.points[0].trackId
    assert returned.points[0].deprecated.measured is True

  @pytest.mark.parametrize(
    ("d_rel", "v_rel"),
    (
      (40.0 + MAX_TRACK_DISTANCE_DELTA_M + 0.5, -2.0),
      (40.5, -2.0 + MAX_TRACK_VELOCITY_DELTA_MPS + 0.5),
    ),
  )
  def test_discontinuous_slot_reuse_gets_new_identity(self, d_rel, v_rel):
    radar = _make_bosch_interface()
    first = _run_cycle(radar)

    reused = _run_cycle(radar, d_rel=d_rel, v_rel=v_rel)

    assert len(reused.points) == 1
    assert reused.points[0].trackId != first.points[0].trackId


class TestBoschHealth:
  @pytest.mark.parametrize(
    ("signal", "radar_fault", "temporary_unavailable"),
    (
      ("RADC_HWFail", True, False),
      ("RADC_SGUFail", False, False),
      ("RADC_SensorDirty", False, True),
    ),
  )
  def test_known_health_signal_classification(self, signal, radar_fault, temporary_unavailable):
    radar = _make_bosch_interface()
    radar.rcp.vl["TeslaRadarSguInfo"][signal] = 1

    result = _run_cycle(radar)

    assert result.errors.radarFault is radar_fault
    assert result.errors.radarUnavailableTemporary is temporary_unavailable

  def test_consistency_bit_is_diagnostic_only(self):
    radar = _make_bosch_interface()
    radar.rcp.vl["TeslaRadarSguInfo"]["RADC_SGUInfoConsistBit"] = 1

    result = _run_cycle(radar)

    assert result.errors.radarFault is False
    assert result.errors.radarUnavailableTemporary is False

  def test_unknown_alert_bit_is_diagnostic_only(self):
    radar = _make_bosch_interface()
    radar.rcp.vl["TeslaRadarAlertMatrix"]["RADC_a001_ecuInternalPerf"] = 1

    result = _run_cycle(radar)

    assert result.errors.radarFault is False
    assert result.errors.radarUnavailableTemporary is False

  def test_sgufail_with_frozen_table_is_radar_fault(self):
    radar = _make_bosch_interface()
    radar.rcp.vl["TeslaRadarSguInfo"]["RADC_SGUFail"] = 1
    for slot in range(4):
      radar.rcp.vl[f"RadarPoint{slot}_A"] = _point_a(d_rel=10.0 + slot * 5, v_rel=0.0)
      radar.rcp.vl[f"RadarPoint{slot}_B"] = _point_b()

    assert _run_frozen_table(radar).errors.radarFault is False
    assert _run_frozen_table(radar).errors.radarFault is False
    assert _run_frozen_table(radar).errors.radarFault is True

  def test_frozen_table_without_sgufail_is_not_fault(self):
    radar = _make_bosch_interface()
    for slot in range(4):
      radar.rcp.vl[f"RadarPoint{slot}_A"] = _point_a(d_rel=10.0 + slot * 5, v_rel=0.0)
      radar.rcp.vl[f"RadarPoint{slot}_B"] = _point_b()

    assert _run_frozen_table(radar).errors.radarFault is False
    assert _run_frozen_table(radar).errors.radarFault is False
    assert _run_frozen_table(radar).errors.radarFault is False

  def test_ignore_hw_fail_param_does_not_set_radar_fault(self, monkeypatch):
    radar = _make_bosch_interface()
    radar.rcp.vl["TeslaRadarSguInfo"]["RADC_HWFail"] = 1
    monkeypatch.setattr(radar_interface_module, "nap_conf", SimpleNamespace(radar_ignore_hw_fail=True))

    result = _run_cycle(radar)

    assert result.errors.radarFault is False
    assert result.errors.radarUnavailableTemporary is False

  def test_ignore_hw_fail_leaves_sensor_dirty_temp_unavailable(self, monkeypatch):
    radar = _make_bosch_interface()
    radar.rcp.vl["TeslaRadarSguInfo"]["RADC_SensorDirty"] = 1
    monkeypatch.setattr(radar_interface_module, "nap_conf", SimpleNamespace(radar_ignore_hw_fail=True))

    result = _run_cycle(radar)

    assert result.errors.radarFault is False
    assert result.errors.radarUnavailableTemporary is True

  def test_ignore_hw_fail_drops_frozen_sgufail_tracks_without_fault(self, monkeypatch):
    radar = _make_bosch_interface()
    radar.table_freeze = BoschTableFreezeWatch()
    monkeypatch.setattr(radar_interface_module, "nap_conf", SimpleNamespace(radar_ignore_hw_fail=True))
    radar.rcp.vl["TeslaRadarSguInfo"]["RADC_HWFail"] = 1
    radar.rcp.vl["TeslaRadarSguInfo"]["RADC_SGUFail"] = 1
    for slot in range(4):
      radar.rcp.vl[f"RadarPoint{slot}_A"] = _point_a(d_rel=10.0 + slot * 5, v_rel=0.0)
      radar.rcp.vl[f"RadarPoint{slot}_B"] = _point_b()

    for _ in range(39):
      early = _run_frozen_table(radar)
      assert early.errors.radarFault is False  # HWFail is ignored; freeze not latched yet.
    result = _run_frozen_table(radar)
    assert result.errors.radarFault is False
    assert len(result.points) == 0

  def test_frozen_sgufail_still_faults_when_ignore_hw_fail_off(self, monkeypatch):
    radar = _make_bosch_interface()
    radar.table_freeze = BoschTableFreezeWatch()
    monkeypatch.setattr(radar_interface_module, "nap_conf", SimpleNamespace(radar_ignore_hw_fail=False))
    radar.rcp.vl["TeslaRadarSguInfo"]["RADC_SGUFail"] = 1
    for slot in range(4):
      radar.rcp.vl[f"RadarPoint{slot}_A"] = _point_a(d_rel=10.0 + slot * 5, v_rel=0.0)
      radar.rcp.vl[f"RadarPoint{slot}_B"] = _point_b()

    for _ in range(39):
      assert _run_frozen_table(radar).errors.radarFault is False
    assert _run_frozen_table(radar).errors.radarFault is True

  def test_ignore_hw_fail_is_resolved_live_each_update(self, monkeypatch):
    radar = _make_bosch_interface()
    radar.rcp.vl["TeslaRadarSguInfo"]["RADC_HWFail"] = 1
    ns = SimpleNamespace(radar_ignore_hw_fail=False)
    monkeypatch.setattr(radar_interface_module, "nap_conf", ns)

    assert _run_cycle(radar).errors.radarFault is True
    ns.radar_ignore_hw_fail = True
    assert _run_cycle(radar).errors.radarFault is False

  def test_ignore_hw_fail_file_fallback_when_sources_raise(self, monkeypatch, tmp_path):
    radar = _make_bosch_interface()
    radar.rcp.vl["TeslaRadarSguInfo"]["RADC_HWFail"] = 1
    param_file = tmp_path / "NAPRadarIgnoreHwFail"
    param_file.write_bytes(b"1")

    class _MissingKey:
      @property
      def radar_ignore_hw_fail(self):
        raise AttributeError("unknown key")

    monkeypatch.setattr(radar_interface_module, "nap_conf", _MissingKey())
    monkeypatch.setattr(
      radar_interface_module,
      "_ignore_hw_fail_from_params",
      lambda: (_ for _ in ()).throw(RuntimeError("params_pyx")),
    )
    monkeypatch.setattr(radar_interface_module, "IGNORE_HW_FAIL_PATH", str(param_file))

    result = _run_cycle(radar)

    assert result.errors.radarFault is False

  def test_ignore_hw_fail_file_zero_does_not_ignore(self, monkeypatch, tmp_path):
    radar = _make_bosch_interface()
    radar.rcp.vl["TeslaRadarSguInfo"]["RADC_HWFail"] = 1
    param_file = tmp_path / "NAPRadarIgnoreHwFail"
    param_file.write_bytes(b"0")

    class _MissingKey:
      @property
      def radar_ignore_hw_fail(self):
        raise AttributeError("unknown key")

    monkeypatch.setattr(radar_interface_module, "nap_conf", _MissingKey())
    monkeypatch.setattr(
      radar_interface_module,
      "_ignore_hw_fail_from_params",
      lambda: (_ for _ in ()).throw(RuntimeError("params_pyx")),
    )
    monkeypatch.setattr(radar_interface_module, "IGNORE_HW_FAIL_PATH", str(param_file))

    result = _run_cycle(radar)

    assert result.errors.radarFault is True
