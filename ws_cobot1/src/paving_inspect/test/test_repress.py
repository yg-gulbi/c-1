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
    assert r['status'] == 'STEP_FAIL' and r['repress_rounds'] == 3 and r['repressed'] is False
    assert sum(1 for e in robot.log if e[0] == 'tap') == 3


def test_over_force_is_insert_fail():
    by, res, _ = run([123.0], tap_force=35.0)
    r = by[BAD]
    assert r['status'] == 'INSERT_FAIL' and r['repress_rounds'] == 1 and '힘 한계' in r['note']
    assert summarize(res)['INSERT_FAIL'] == 1
