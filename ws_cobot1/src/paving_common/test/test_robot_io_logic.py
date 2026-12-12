from paving_common.robot_io import end_of_travel


def test_rest_on_floor_counts_as_contact():
    # 5번 칸 실기 사례: 바닥 -37 에 닿았지만 힘 2.49 N < 3 N, 명령 최저 -46.1
    r = end_of_travel(-37.0, -46.1, 2.49)
    assert r.ok and r.z == -37.0 and r.reason == 'rest_contact'


def test_reached_limit_is_below_limit():
    r = end_of_travel(-45.5, -46.1, 0.4)          # 최저 높이 2 mm 안 → 아무것도 없음
    assert not r.ok and r.z is None and r.reason == 'below_limit'
    assert end_of_travel(None, -46.1, 0.0).reason == 'below_limit'


def test_rest_margin_setting():
    assert end_of_travel(-43.0, -46.1, 1.0, rest_margin=2.0).reason == 'rest_contact'
    assert end_of_travel(-43.0, -46.1, 1.0, rest_margin=5.0).reason == 'below_limit'


def test_tap_targets():
    from paving_common.robot_io import tap_targets
    assert tap_targets(-21.0, {'lift_mm': 5.0, 'depth_mm': 2.0}) == (-16.0, -23.0)
    assert tap_targets(-21.0, {'lift_mm': 5.0, 'depth_mm': 40.0}, z_min=-50.0) == (-16.0, -50.0)


def test_early_stop_is_not_a_top():
    # 12-12 실기: target -11.55, missing 8 → 빈칸 바닥 영역은 -19.55 아래. 4.46 에서 힘 없이 끝남 → early_stop
    r = end_of_travel(4.46, -36.55, 1.76, 2.0, rest_below_z=-19.55)
    assert not r.ok and r.reason == 'early_stop'
    assert end_of_travel(-11.0, -36.55, 1.8, 2.0, rest_below_z=-19.55).reason == 'early_stop'
    assert end_of_travel(-28.5, -36.55, 1.8, 2.0, rest_below_z=-19.55).reason == 'rest_contact'   # 빈칸 바닥


def test_retry_early_stop_once():
    from paving_common.robot_io import ProbeResult, retry_early_stop
    seq = iter([ProbeResult(False, 4.4, 'early_stop'), ProbeResult(True, -7.0, 'contact')])
    log = []
    r = retry_early_stop(lambda: next(seq), log)
    assert r.ok and r.z == -7.0 and log == [('early_stop', 4.4)]
    seq = iter([ProbeResult(False, 4.4, 'early_stop'), ProbeResult(False, 4.0, 'early_stop')])
    r = retry_early_stop(lambda: next(seq), [])
    assert not r.ok and r.reason == 'early_stop>early_stop'
