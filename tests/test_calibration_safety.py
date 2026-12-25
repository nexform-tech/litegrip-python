"""Calibration persistence / validation safety regressions (round-2 audit)."""
from __future__ import annotations

import json
import os
from types import SimpleNamespace

import pytest

import _sdkpath  # noqa: F401
import litegrip.gripper as gmod
from litegrip import LiteGrip, CALIB_TEMPLATES
from litegrip.exceptions import CommandError, HardwareError


@pytest.fixture
def isolated_home(monkeypatch, tmp_path):
    for key in ("LITEGRIP_CALIB", "HOME", "USERPROFILE", "HOMEDRIVE", "HOMEPATH"):
        monkeypatch.delenv(key, raising=False)
    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.setenv("USERPROFILE", str(tmp_path))
    return tmp_path


def test_save_uncalibrated_preserves_calibrated_false(isolated_home, tmp_path):
    g = LiteGrip("can0", canfd_mode=False)
    path = tmp_path / "uncal.json"
    g.save_calibration(str(path))
    data = json.loads(path.read_text())
    assert data["calibrated"] is False
    h = LiteGrip("can0", canfd_mode=False)
    assert h.load_calibration(path=str(path)) is True
    assert h.config.calibrated is False


def test_save_calibration_is_atomic_on_serialization_failure(
        isolated_home, tmp_path, monkeypatch):
    g = LiteGrip("can0", canfd_mode=False)
    path = tmp_path / "cal.json"
    g.save_calibration(str(path))
    original = path.read_text()

    real_dump = json.dump

    def partial_dump(data, f, **kw):
        f.write('{"partial": ')
        f.flush()
        raise OSError("disk full")

    monkeypatch.setattr(json, "dump", partial_dump)
    with pytest.raises(OSError):
        g.save_calibration(str(path))
    assert path.read_text() == original
    assert not [p for p in tmp_path.iterdir() if p.name.endswith(".tmp")]


def test_save_calibration_refuses_shipped_factory_and_templates(tmp_path):
    g = LiteGrip("can0", canfd_mode=False)
    with pytest.raises(CommandError):
        g.save_calibration(str(gmod._FACTORY_CALIB))
    for tpl in CALIB_TEMPLATES.values():
        with pytest.raises(CommandError):
            g.save_calibration(str(tpl))


def test_save_calibration_rejects_nan_geometry(isolated_home, tmp_path):
    g = LiteGrip("can0", canfd_mode=False)
    g._config.rad_to_mm = float("nan")
    path = tmp_path / "cal.json"
    with pytest.raises(CommandError):
        g.save_calibration(str(path))
    assert not path.exists()


def test_load_explicit_malformed_json_raises_and_keeps_config(
        isolated_home, tmp_path):
    bad = tmp_path / "bad.json"
    bad.write_text("{not json")
    g = LiteGrip("can0", canfd_mode=False)
    before = (g.config.pos_closed_rad, g.config.pos_open_rad,
              g.config.rad_to_mm, g.config.calibrated)
    with pytest.raises(CommandError):
        g.load_calibration(path=str(bad))
    assert (g.config.pos_closed_rad, g.config.pos_open_rad,
            g.config.rad_to_mm, g.config.calibrated) == before


def test_load_explicit_null_json_raises_command_error(isolated_home, tmp_path):
    nulls = tmp_path / "null.json"
    nulls.write_text("null")
    g = LiteGrip("can0", canfd_mode=False)
    with pytest.raises(CommandError):
        g.load_calibration(path=str(nulls))


def test_validation_hardening_rejects_bad_types_and_ranges(tmp_path):
    good = {
        "channel": "can0", "zero_position_rad": 0.5,
        "max_position_rad": -0.9, "rad_to_mm": 70.0,
    }
    gmod._validate_calibration_data(good, "x")
    cases = [
        {**good, "can_id": float("inf")},
        {**good, "can_id": True},
        {**good, "can_id": 0x800},
        {**good, "mst_id": -1},
        {**good, "canfd_mode": "false"},
        {**good, "calibrated": "false"},
        {**good, "kp": -1},
        {**good, "zero_position_rad": True},
    ]
    for case in cases:
        with pytest.raises(CommandError):
            gmod._validate_calibration_data(case, "x")


def test_clear_fault_failure_clears_stale_enabled_flag():
    g = LiteGrip("can0", canfd_mode=False)

    class FakeCan:
        def clear_fault(self):
            return False

        def get_error(self):
            return 9

    g._can = FakeCan()
    g._connected = True
    g._enabled = True
    with pytest.raises(HardwareError):
        g.clear_fault()
    assert g._enabled is False
    assert not (g._status_flags & gmod.GripperStatus.ENABLED)


def test_stop_early_exit_sets_accurate_last_send_error():
    g = LiteGrip("can0", canfd_mode=False)
    assert g.stop() is False
    assert "未连接" in str(g.last_send_error)
    g._can = SimpleNamespace()
    g._enabled = False
    assert g.stop() is False
    assert "未使能" in str(g.last_send_error)


def test_request_stop_aborts_write_zero_before_zero_write():
    class FakeCan:
        def __init__(self):
            self.calls = []

        def get_position(self):
            return 0.1

        def control_mit_stream(self, **kw):
            self.calls.append("stream")
            g.request_stop()

        def update_state(self, **kw):
            return True

        def disable(self):
            self.calls.append("disable")
            return True

        def set_zero(self):
            self.calls.append("set_zero")
            return True

        def enable(self):
            self.calls.append("enable")
            return True

    g = LiteGrip("can0", canfd_mode=False)
    fake = FakeCan()
    g._can = fake
    g._connected = True
    g._enabled = True
    with pytest.raises(HardwareError):
        g.write_zero()
    assert "set_zero" not in fake.calls
    assert "enable" not in fake.calls
