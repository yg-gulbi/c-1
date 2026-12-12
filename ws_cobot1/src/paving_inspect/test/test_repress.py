"""두드려 넣기 (repress) 흐름: 가짜 로봇의 on_tap 으로 표면 높이를 바꿔 시험한다."""
import os
import sys

from paving_common.fake_robot import FakeRobotIO
from paving_inspect.decision import AutoDecider
from paving_inspect.inspector import run_inspection, summarize

sys.path.insert(0, os.path.dirname(__file__))
from test_inspector_fake import CFG, WS  # noqa: E402

TAP = {'count': 5, 'lift_mm': 5.0, 'depth_mm': 2.0, 'vel': 40.0, 'max_force_n': 30.0, 'max_rounds': 3}
CFG_T = {**CFG, 'tap': TAP, 'judge': {**CFG['judge'], 'tolerance': 1.0}}
BAD = 6                                   # 시험할 칸 (legacy 번호, 가운데 줄)


def _first_point():
    from paving_common.geometry import AreaFrame
    from paving_inspect.layout import build_cells
    frame = AreaFrame((400.0, -150.0), (700.0, -150.0))
    c = next(c for c in build_cells(CFG['layout']) if c.cell_id == 1)
    return tuple(round(v, 3) for v in frame.to_base(*c.points_uv[0]))


FIRST = _first_point()


def board(bad_z):
    """BAD 칸만 bad_z[0], 나머지 120.0. bad_z 는 리스트라 on_tap 에서 바꿀 수 있다."""
    from paving_common.geometry import AreaFrame
    from paving_inspect.layout import build_cells
    frame = AreaFrame((400.0, -150.0), (700.0, -150.0))
    pts = {tuple(round(v, 3) for v in frame.to_base(*uv))
           for c in build_cells(CFG['layout']) if c.cell_id == BAD for uv in c.points_uv}

    def surface(x, y):
        return bad_z[0] if (round(x, 3), round(y, 3)) in pts else 120.0
    return surface


def run(bad_z, on_tap=None, tap_force=10.0, choice='repress'):
    robot = FakeRobotIO(WS, board(bad_z), on_tap=on_tap, tap_force=tap_force)
    d = AutoDecider({'STEP_FAIL': choice})
    res = run_inspection(robot, CFG_T, decider=d)
    return {r['cell_id']: r for r in res}, res, robot


def test_high_block_repress_then_pass():
    z = [123.0]                            # 평균보다 약 2.8 높음

    def tap(x, y, n):
        z[0] -= 1.5                        # 한 라운드에 1.5 mm 내려감
    by, res, robot = run(z, on_tap=tap)
    r = by[BAD]
    assert r['status'] == 'PASS' and r['repressed'] is True and r['repress_rounds'] == 2
    assert r['repress_taps'] == 10 and r['z_before_points_mm'] == [123.0, 123.0]
    assert r['z_after_points_mm'] == [120.0, 120.0] and r['operator_action'] == 'repress'
    assert summarize(res)['repressed_cells'] == [BAD]
    # 평균(ref)은 처음 값 고정
    assert r['ref_z_mm'] == res[0]['ref_z_mm']
    assert sum(1 for e in robot.log if e[0] == 'tap') == 2


def test_low_block_cannot_repress():
    by, _, robot = run([117.0])           # 꺼진 블록
    r = by[BAD]
    assert r['status'] == 'STEP_FAIL' and r['repress_rounds'] == 0 and 'replace' in r['note']
    assert not any(e[0] == 'tap' for e in robot.log)


def test_repress_gives_up_after_max_rounds():
    by, _, robot = run([123.0])           # 두드려도 안 내려감
    r = by[BAD]
    assert r['status'] == 'INSERT_FAIL' and r['insert_fail_reason'] == 'no_improve'
    assert r['repress_rounds'] == 3 and r['repressed'] is False and len(r['repress_detail']) == 3
    assert sum(1 for e in robot.log if e[0] == 'tap') == 3


def test_over_max_force_continues_and_remeasures():
    z = [123.0]

    def tap(x, y, n):
        z[0] -= 1.5
    by, res, _ = run(z, on_tap=tap, tap_force=46.0)        # 40 N 넘지만 80 N 미만 → 계속
    r = by[BAD]
    assert r['status'] == 'PASS' and r['repressed'] and r['repress_over_force'] == 10
    assert r['repress_peak_force_n'] == 46.0 and '한계 초과 5번' in r['repress_detail'][0]


def test_abort_force_is_insert_fail():
    by, res, _ = run([123.0], tap_force=85.0)
    r = by[BAD]
    assert r['status'] == 'INSERT_FAIL' and r['insert_fail_reason'] == 'abort_force' and r['repress_rounds'] == 1
    assert summarize(res)['INSERT_FAIL'] == 1


def test_tilted_block_repress_high_end_then_pass():
    from paving_common.geometry import AreaFrame
    from paving_inspect.layout import build_cells
    frame = AreaFrame((400.0, -150.0), (700.0, -150.0))
    cell = next(c for c in build_cells(CFG['layout']) if c.cell_id == BAD)
    pts = [tuple(round(v, 3) for v in frame.to_base(*uv)) for uv in cell.points_uv]
    z = {pts[0]: 121.2, pts[1]: 118.6}      # 두 점 모두 평균 ±2 안, 칸 안 차이 2.6 mm

    def surface(x, y):
        return z.get((round(x, 3), round(y, 3)), 120.0)

    def tap(x, y, n):
        z[(round(x, 3), round(y, 3))] -= 1.5   # 친 점만 내려감

    cfg = {**CFG, 'tap': TAP, 'judge': {**CFG['judge'], 'tolerance': 2.0, 'tilt_tol_mm': 2.0}}
    robot = FakeRobotIO(WS, surface, on_tap=tap)
    res = run_inspection(robot, cfg, decider=AutoDecider({'STEP_FAIL': 'repress'}))
    r = {x['cell_id']: x for x in res}[BAD]
    assert r['status'] == 'PASS' and r['repressed'] is True and r['repress_rounds'] == 1
    assert r['z_before_points_mm'] == [121.2, 118.6] and r['z_after_points_mm'] == [119.7, 118.6]
    assert r['tilt_mm'] == 1.1 and r['fail_reason'] is None
    assert [e for e in robot.log if e[0] == 'tap'][0][1:] == pts[0]   # 높은 쪽을 쳤다


def test_tilt_reported_in_csv(tmp_path):
    import csv
    from paving_inspect.inspector import write_csv
    by, res, _ = run([120.0])
    rows = list(csv.DictReader(open(write_csv(res, str(tmp_path)), encoding='utf-8-sig')))
    assert 'tilt_mm' in rows[0] and 'fail_reason' in rows[0]


def test_early_stop_then_retry_gives_real_top():
    """하강이 블록 위 허공에서 힘 없이 끝나면(early_stop) 같은 점을 다시 잰다."""
    calls = {'n': 0}
    base = board([120.0])

    def surface(x, y):
        calls['n'] += 1
        return ('stop', 135.0) if calls['n'] == 1 else base(x, y)   # 맨 처음 하강만 135 에서 멈춤
    robot = FakeRobotIO(WS, surface)
    res = run_inspection(robot, CFG_T)
    assert all(r['status'] == 'PASS' for r in res)
    assert sum(1 for e in robot.log if e[0] == 'early_stop') == 1
    assert 'early_stop' not in str([r['probe_reasons'] for r in res])   # 재측정으로 정상 접촉


def test_early_stop_twice_is_probe_failure():
    base = board([120.0])

    def surface(x, y):
        z = base(x, y)
        return ('stop', 135.0) if z == 120.0 and (round(x, 3), round(y, 3)) == FIRST else z
    robot = FakeRobotIO(WS, surface)
    by = {r['cell_id']: r for r in run_inspection(robot, CFG_T)}
    bad = [r for r in by.values() if r['status'] == 'PROBE_TIMEOUT']
    assert len(bad) == 1 and 'early_stop>early_stop' in bad[0]['probe_reasons'][0]
    assert sum(1 for e in robot.log if e[0] == 'early_stop') == 1


def test_repress_invalid_when_remeasure_jumps_up():
    """두드린 뒤 재측정이 전보다 1 mm 넘게 높으면(두 번 모두) 무효 → 두드리기 중단, STEP_FAIL 유지."""
    z = [123.0]
    tapped = {'v': False}

    def tap(x, y, n):
        tapped['v'] = True
    base = board(z)

    def surface(x, y):
        v = base(x, y)
        return v + 5.0 if tapped['v'] and v == 123.0 else v     # 두드린 뒤 BAD 칸이 5 mm 높게 재짐
    robot = FakeRobotIO(WS, surface, on_tap=tap)
    res = run_inspection(robot, CFG_T, decider=AutoDecider({'STEP_FAIL': 'repress'}))
    r = {x['cell_id']: x for x in res}[BAD]
    assert r['status'] == 'STEP_FAIL' and r['repress_invalid_probe'] is True and r['repress_rounds'] == 1
    assert r['z_points_mm'] == [123.0, 123.0] and '무효' in r['note']
    assert sum(1 for e in robot.log if e[0] == 'tap') == 1


def _cfg_nb(tol=1.5, ntol=2.0):
    return {**CFG, 'tap': TAP, 'judge': {**CFG['judge'], 'tolerance': tol, 'neighbor_tol_mm': ntol}}


def test_neighbor_fail_then_repress_pass():
    # BAD 칸만 +2.2 → 평균 대비 +2.1 은 tol 2.5 안이지만 이웃 차이 2.2 > 2.0 → STEP_FAIL(neighbor)
    z = [122.2]

    def tap(x, y, n):
        z[0] -= 1.0
    robot = FakeRobotIO(WS, board(z), on_tap=tap)
    res = run_inspection(robot, _cfg_nb(tol=2.5), decider=AutoDecider({'STEP_FAIL': 'repress'}))
    r = {x['cell_id']: x for x in res}[BAD]
    assert r['fail_reason'] is None and r['status'] == 'PASS' and r['repressed'] is True
    assert r['repress_rounds'] == 1 and r['neighbor_max_diff_mm'] == 1.2


def test_neighbor_fail_reason_recorded():
    res = run_inspection(FakeRobotIO(WS, board([122.2])), _cfg_nb(tol=2.5))
    r = {x['cell_id']: x for x in res}[BAD]
    assert r['status'] == 'STEP_FAIL' and r['fail_reason'] == 'neighbor'
    assert r['neighbor_detail'] and all('2.20 mm' in d for d in r['neighbor_detail'])
    others = [x for x in res if x['cell_id'] != BAD]
    assert all(x['status'] == 'PASS' for x in others)          # 이웃 쪽은 평균에 더 가까워 통과


def test_low_neighbor_fail_not_repressed():
    res = run_inspection(FakeRobotIO(WS, board([117.8])), _cfg_nb(tol=2.5), decider=AutoDecider({'STEP_FAIL': 'repress'}))
    r = {x['cell_id']: x for x in res}[BAD]
    assert r['status'] == 'STEP_FAIL' and r['fail_reason'] == 'neighbor' and 'replace' in r['note']
    assert r['repress_rounds'] == 0
