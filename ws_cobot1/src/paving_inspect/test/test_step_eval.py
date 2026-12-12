import pytest

from paving_inspect.step_eval import (MISSING, PASS, PROBE_TIMEOUT, STEP_FAIL, classify_point,
                                      judge_block, reference_z)

T, TOL, MISS = 120.0, 1.0, 8.0


@pytest.mark.parametrize('z,expected', [
    (120.0, PASS), (121.0, PASS), (119.0, PASS),          # 범위 안·경계
    (121.01, STEP_FAIL), (118.9, STEP_FAIL),              # 초과
    (112.5, STEP_FAIL), (111.9, MISSING), (105.0, MISSING),  # 깊이 박힘 vs 빈 칸
    (None, PROBE_TIMEOUT),
])
def test_classify_point(z, expected):
    assert classify_point(z, T, TOL, MISS) == expected


def test_missing_uses_target_not_mean():
    # 평균이 높게 잡혀도 젠가 없음 판정은 고정 target_z 기준
    assert classify_point(113.0, 123.0, TOL, MISS, target_z=T) == STEP_FAIL
    assert classify_point(111.0, 123.0, TOL, MISS, target_z=T) == MISSING


def test_reference_mean_excludes_missing_and_timeout():
    ref = reference_z([120.0, 121.0, None, 105.0, 122.0], T, MISS)
    assert ref == pytest.approx(121.0)


def test_reference_fixed_and_empty():
    assert reference_z([125.0], T, MISS, mode='fixed') == T
    assert reference_z([None, 105.0], T, MISS) is None


def test_block_pass():
    status, worst, mean, _ = judge_block([120.4, 119.7], T, TOL, MISS)
    assert status == PASS and worst == pytest.approx(0.4) and mean == pytest.approx(0.05)


def test_block_against_mean_ref():
    # 전체가 target보다 3 mm 높아도 평균(123) 기준이면 합격
    assert judge_block([123.2, 122.9], 123.0, TOL, MISS, target_z=T)[0] == PASS


def test_block_tilted_fails():
    assert judge_block([120.2, 121.6], T, TOL, MISS)[0] == STEP_FAIL


def test_block_missing():
    assert judge_block([105.0, 105.2], T, TOL, MISS)[0] == MISSING


def test_block_no_valid_ref():
    status, worst, _, _ = judge_block([105.0, 105.2], None, TOL, MISS, target_z=T)
    assert status == MISSING and worst is None


def test_block_timeout_not_counted_as_pass():
    status, *_ = judge_block([120.0, None], T, TOL, MISS)
    assert status == PROBE_TIMEOUT


def test_boundary_inclusive_setting():
    # 편차가 정확히 tolerance(2.0)일 때: inclusive true → PASS, false → STEP_FAIL
    assert classify_point(122.0, T, 2.0, MISS) == PASS
    assert classify_point(118.0, T, 2.0, MISS, inclusive=False) == STEP_FAIL
    assert judge_block([122.0, 118.0], T, 2.0, MISS, target_z=T, inclusive=True)[0] == PASS
    assert judge_block([122.0, 118.0], T, 2.0, MISS, target_z=T, inclusive=False)[0] == STEP_FAIL
    assert judge_block([121.9, 118.1], T, 2.0, MISS, target_z=T, inclusive=False)[0] == PASS


def test_tilt_fails_even_when_both_points_near_mean():
    from paving_inspect.step_eval import block_tilt, fail_reason
    zs = [-9.68, -12.58]                       # 12-12 실기 3번 칸: 평균 -10.67 ±2 안이지만 2.9 mm 기울어짐
    st, worst, mean, states = judge_block(zs, -10.671, 2.0, 8.0, -11.55, True, tilt_tol=2.0)
    assert states == ['PASS', 'PASS'] and st == 'STEP_FAIL'
    assert abs(block_tilt(zs, states) - 2.9) < 1e-9 and fail_reason(states, 2.9, 2.0) == 'tilt'
    assert judge_block(zs, -10.671, 2.0, 8.0, -11.55, True, tilt_tol=None)[0] == 'PASS'   # 끄면 기존 동작


def test_small_tilt_passes_and_reasons():
    from paving_inspect.step_eval import fail_reason
    assert judge_block([-10.0, -11.4], -10.6, 2.0, 8.0, -11.55, True, tilt_tol=2.0)[0] == 'PASS'
    assert fail_reason(['STEP_FAIL', 'PASS'], 3.0, 2.0) == 'step+tilt'
    assert fail_reason(['STEP_FAIL', 'PASS'], 1.0, 2.0) == 'step'


def test_neighbor_eval_farther_cell_fails():
    from paving_inspect.step_eval import neighbor_eval, neighbors_of
    pos = {9: (0, 0), 10: (0, 1), 11: (0, 2), 12: (0, 3), 8: (1, 0)}
    assert neighbors_of(9, pos) == [8, 10] and neighbors_of(11, pos) == [10, 12]
    h = {9: -6.0, 10: -8.33, 11: -8.0, 12: -7.9, 8: None}       # 8번 빈칸 → 비교 제외
    ref = -7.5
    f9 = neighbor_eval(9, h, pos, ref, 2.0)
    f10 = neighbor_eval(10, h, pos, ref, 2.0)
    assert f9[0] and f9[3] and f9[2] == ['칸 10과 2.33 mm'] and abs(f9[1] - 2.33) < 1e-9
    assert not f10[0]                                        # 평균에 더 가까운 쪽은 통과
    assert not neighbor_eval(9, h, pos, ref, 0)[0]           # 0 이면 끔
    assert not neighbor_eval(9, h, pos, ref, 2.5)[0]
