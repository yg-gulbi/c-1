from datetime import datetime

import pytest

from paving_common.fake_robot import FakeRobotIO
from paving_common.geometry import AreaFrame, Workspace
from paving_inspect.calibration import (apply_calibration, load_calibration, make_record, measure_points,
                                        save_calibration, thickness_warning)

WS = Workspace((-800, 800), (-800, 800), (-55, 600))
FRAME = AreaFrame((370.49, 112.32), (670.49, 112.32))
P = {'contact_n': 3.0}


def test_measure_points_mean_and_failure():
    robot = FakeRobotIO(WS, lambda x, y: -21.0 if x < 400 else -21.4)
    z = measure_points(robot, FRAME, [[20.0, 12.0], [40.0, 12.0]], 20.0, -50.0, [0, 180, 0], P)
    assert z == pytest.approx(-21.2)
    robot = FakeRobotIO(WS, lambda x, y: None)          # 접촉 없음 → None (SR-F02)
    assert measure_points(robot, FRAME, [[37.5, 12.0]], 20.0, -50.0, [0, 180, 0], P) is None


def test_record_and_thickness_warning():
    rec = make_record(-21.1, -35.0, [[37.5, 12.0]], 'GripperDA_v1', datetime(2026, 12, 11, 10, 0))
    assert rec['thickness'] == pytest.approx(13.9) and rec['time'] == '2026-12-11T10:00:00'
    assert thickness_warning(rec, 14.0) is None
    assert thickness_warning(rec, 15.0) is not None      # 1.1 mm 차이 → 경고
    skipped = make_record(-21.1, None, [[37.5, 12.0]], '')
    assert skipped['floor_z'] is None and skipped['thickness'] is None
    assert thickness_warning(skipped, 14.0) is None


def test_save_load_roundtrip(tmp_path):
    rec = make_record(-21.1, -35.0, [[37.5, 12.0]], 'GripperDA_v1')
    path = save_calibration(str(tmp_path / 'sub' / 'calibration.yaml'), rec)
    assert load_calibration(path) == rec


def test_load_failures(tmp_path):
    assert load_calibration('') is None
    assert load_calibration(str(tmp_path / 'none.yaml')) is None
    bad = tmp_path / 'bad.yaml'
    bad.write_text('top_z: [1, 2\n', encoding='utf-8')
    assert load_calibration(str(bad)) is None
    no_top = tmp_path / 'no_top.yaml'
    no_top.write_text('floor_z: -35.0\n', encoding='utf-8')
    assert load_calibration(str(no_top)) is None


def test_apply_calibration(tmp_path):
    path = save_calibration(str(tmp_path / 'c.yaml'), make_record(-20.6, -35.0, [[37.5, 12.0]], ''))
    cfg = {'judge': {'target_z': -21.1, 'calibration_file': path}}
    ok, _ = apply_calibration(cfg)
    assert ok and cfg['judge']['target_z'] == pytest.approx(-20.6)
    cfg = {'judge': {'target_z': -21.1, 'calibration_file': str(tmp_path / 'none.yaml')}}
    assert apply_calibration(cfg)[0] is False and cfg['judge']['target_z'] == -21.1
    cfg = {'judge': {'target_z': -21.1, 'calibration_file': ''}}
    assert apply_calibration(cfg)[0] is False and cfg['judge']['target_z'] == -21.1


def test_measure_points_height_source():
    from paving_common.robot_io import ProbeResult
    from paving_inspect.calibration import measure_points

    class R:
        def __init__(self, zc):
            self.zc = zc

        def probe_z(self, *a):
            return ProbeResult(True, -11.55, 'contact', 8.0, self.zc)

    class F:
        def to_base(self, u, v):
            return u, v
    assert measure_points(R(-11.23), F(), [[0, 0]], 20, -50, [0, 180, 0], {}, None, 'contact') == -11.23
    assert measure_points(R(None), F(), [[0, 0]], 20, -50, [0, 180, 0], {}, None, 'contact') == -11.55
    assert measure_points(R(-11.23), F(), [[0, 0]], 20, -50, [0, 180, 0], {}) == -11.55
