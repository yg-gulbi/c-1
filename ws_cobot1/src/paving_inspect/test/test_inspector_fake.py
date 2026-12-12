import csv

import pytest

from paving_common.fake_robot import FakeRobotIO
from paving_common.geometry import AreaFrame, Workspace
from paving_inspect.inspector import run_inspection, summarize, write_csv
from paving_inspect.layout import build_cells

CFG = {
    'area': {'origin_xy': [400.0, -150.0], 'x_axis_point_xy': [700.0, -150.0], 'tool_orient': [0, 180, 0]},
    'layout': {'cols': 4, 'rows': 3, 'block': {'length': 75.0, 'width': 25.0, 'thickness': 15.0},
               'joint_gap': 2.0, 'pattern': 'grid', 'probe_offsets_u': [-25.0, 25.0],
               'numbering': 'legacy'},
    'judge': {'target_z': 120.0, 'tolerance': 1.0, 'missing_below': 8.0},
    'probe': {'clear_above': 15.0, 'search_depth': 25.0, 'push_force_n': 5.0, 'contact_n': 3.0,
              'timeout_s': 8.0, 'settle_s': 0.0, 'approach_vel': 60, 'approach_acc': 60,
              'travel_z_above': 60.0, 'stiffness': [3000, 3000, 200, 200, 200, 200]},
}
WS = Workspace((-800, 800), (-800, 800), (5, 600))


def make_surface(raised=(), missing=(), timeout=()):
    frame = AreaFrame((400.0, -150.0), (700.0, -150.0))
    where = {}
    for c in build_cells(CFG['layout']):
        for uv in c.points_uv:
            where[tuple(round(v, 3) for v in frame.to_base(*uv))] = c.cell_id

    def surface(x, y):
        cid = where[(round(x, 3), round(y, 3))]
        if cid in timeout:
            return None
        if cid in missing:
            return 105.0           # 모래면 (젠가 15 mm 아래)
        return 121.5 if cid in raised else 120.3
    return surface


def test_full_run_statuses(tmp_path):
    robot = FakeRobotIO(WS, make_surface(raised={2}, missing={7}, timeout={11}))
    res = run_inspection(robot, CFG)
    by = {r['cell_id']: r['status'] for r in res}
    assert by[2] == 'STEP_FAIL' and by[7] == 'MISSING' and by[11] == 'PROBE_TIMEOUT'
    assert sum(1 for s in by.values() if s == 'PASS') == 9
    s = summarize(res)
    # 기준 = 유효점 평균 (9칸×2점 120.3 + 2번 칸 2점 121.5) / 20 = 120.42, MISSING·TIMEOUT 제외
    assert s['ref_z_mm'] == pytest.approx(120.42)
    assert s['inspected'] == 12 and s['max_abs_dev_mm'] == pytest.approx(1.08)
    path = write_csv(res, str(tmp_path))
    rows = list(csv.DictReader(open(path, encoding='utf-8-sig')))
    assert len(rows) == 12 and rows[0]['cell_id'] == '1'


def test_uniform_offset_passes_with_mean():
    # 전체가 target보다 1.5 mm 높게 깔려도 고르면 합격 (fixed면 전부 STEP_FAIL)
    robot = FakeRobotIO(WS, lambda x, y: 121.5)
    assert {r['status'] for r in run_inspection(robot, CFG)} == {'PASS'}
    fixed = {**CFG, 'judge': {**CFG['judge'], 'reference': 'fixed'}}
    robot = FakeRobotIO(WS, lambda x, y: 121.5)
    assert {r['status'] for r in run_inspection(robot, fixed)} == {'STEP_FAIL'}


def test_judged_after_all_measured():
    robot = FakeRobotIO(WS, make_surface())
    seen = []
    run_inspection(robot, CFG, on_measured=lambda cid, zs: seen.append(('m', cid)),
                   on_result=lambda r: seen.append(('r', r['cell_id'])))
    first_r = next(i for i, e in enumerate(seen) if e[0] == 'r')
    assert all(e[0] == 'm' for e in seen[:first_r]) and first_r == 12


def test_selected_cells_only():
    robot = FakeRobotIO(WS, make_surface())
    res = run_inspection(robot, CFG, cell_ids=[3, 7])
    assert [r['cell_id'] for r in res] == [3, 7]


def test_invalid_area_makes_no_motion():
    bad = {**CFG, 'area': {**CFG['area'], 'origin_xy': [900.0, 0.0], 'x_axis_point_xy': [1200.0, 0.0]}}
    robot = FakeRobotIO(WS, lambda x, y: 120.0)
    with pytest.raises(ValueError):
        run_inspection(robot, bad)
    assert not any(e[0] in ('movel', 'probe') for e in robot.log)


def test_movel_failure_stops_inspection():
    robot = FakeRobotIO(WS, make_surface(), fail_movel=True)
    with pytest.raises(RuntimeError):
        run_inspection(robot, CFG)
    assert not any(e[0] == 'probe' for e in robot.log)


def test_boundary_inclusive_from_config():
    # 평균 120.0 기준으로 칸마다 ±2.0 편차 → inclusive true면 전부 PASS, false면 전부 STEP_FAIL
    def surface(x, y):
        return 122.0 if x < 550 else 118.0     # 앞 두 칸 +2, 뒤 두 칸 -2 → 평균 120
    cfg = {**CFG, 'judge': {**CFG['judge'], 'tolerance': 2.0, 'neighbor_tol_mm': 0}}   # 경계만 시험 (이웃 끔)
    assert {r['status'] for r in run_inspection(FakeRobotIO(WS, surface), cfg)} == {'PASS'}
    cfg = {**CFG, 'judge': {**CFG['judge'], 'tolerance': 2.0, 'boundary_inclusive': False}}
    assert {r['status'] for r in run_inspection(FakeRobotIO(WS, surface), cfg)} == {'STEP_FAIL'}


def test_ui_numbering_reported_ids():
    # HMI 번호: 측정은 위치 순서(도로 쪽 줄부터)지만 보고 번호는 HMI 설치 순서 번호
    cfg = {**CFG, 'layout': {**CFG['layout'], 'numbering': 'ui'}}
    seen = []
    res = run_inspection(FakeRobotIO(WS, lambda x, y: 120.0), cfg, on_measured=lambda cid, zs: seen.append(cid))
    assert seen == [9, 10, 11, 12, 5, 6, 7, 8, 1, 2, 3, 4]
    by = {r['cell_id']: r for r in res}
    assert (by[1]['row'], by[1]['col']) == (0, 0) and (by[5]['row'], by[5]['col']) == (1, 3)
    assert (by[12]['row'], by[12]['col']) == (2, 3)


def test_contact_z_and_sink_recorded(tmp_path):
    res = run_inspection(FakeRobotIO(WS, make_surface(missing={7}, timeout={11})), CFG)
    by = {r['cell_id']: r for r in res}
    assert by[1]['z_contact_points_mm'] == by[1]['z_points_mm'] and by[1]['sink_points_mm'] == [0.0, 0.0]
    assert by[11]['z_contact_points_mm'] == [None, None] and by[11]['sink_points_mm'] == [None, None]
    assert summarize(res)['max_sink_mm'] == 0.0
    rows = list(csv.DictReader(open(write_csv(res, str(tmp_path)), encoding='utf-8-sig')))
    assert 'z_contact_points_mm' in rows[0] and 'sink_points_mm' in rows[0]


class _SinkRobot(FakeRobotIO):
    """닿는 순간 Z 는 표면 그대로, 멈춘 뒤 Z 는 sink 만큼 더 낮게 돌려준다."""
    def __init__(self, ws, surface, sink):
        super().__init__(ws, surface)
        self.sink = sink

    def probe_z(self, x, y, z_start, z_limit, orient, p):
        r = super().probe_z(x, y, z_start, z_limit, orient, p)
        if r.ok and r.reason == 'contact':
            r.z_contact, r.z = r.z, r.z - self.sink(x, y)
        return r


def test_judge_uses_contact_z_by_default():
    surf = make_surface()
    # 칸마다 눌림량이 다르다 (첫 칸 점만 3 mm 눌림) → 멈춘 뒤 Z 로 판정하면 불합격, 닿는 순간 Z 면 합격
    first = {}

    def sink(x, y):
        k = (round(x, 3), round(y, 3))
        first.setdefault('k', k)
        return 3.0 if k == first['k'] else 0.2
    res = run_inspection(_SinkRobot(WS, surf, sink), CFG)
    assert all(r['status'] == 'PASS' for r in res) and res[0]['height_source'] == 'contact'
    r0 = res[0]
    assert r0['z_points_mm'] == r0['z_contact_points_mm'] and r0['sink_points_mm'][0] == 3.0
    first.clear()
    cfg = {**CFG, 'judge': {**CFG['judge'], 'height_source': 'settled'}}
    res2 = run_inspection(_SinkRobot(WS, surf, sink), cfg)
    assert any(r['status'] == 'STEP_FAIL' for r in res2)
