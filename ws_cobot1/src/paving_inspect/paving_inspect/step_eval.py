"""측정값 판정 (SR-F11~F13).

합격 기준 (2026-12-11 팀 결정): 모든 칸을 잰 뒤 측정점 Z 평균(ref_z)을 기준으로,
각 측정점이 ref_z ± tolerance 안이면 합격. 고정 target_z는 측정 높이 계산과
MISSING(젠가 없음) 판정에만 쓴다. MISSING·측정 실패 점은 평균에서 뺀다.
"""
PASS, STEP_FAIL, MISSING, PROBE_TIMEOUT = 'PASS', 'STEP_FAIL', 'MISSING', 'PROBE_TIMEOUT'
EPS = 1e-6


def is_missing(z, target_z, missing_below):
    return z is not None and z - target_z < -missing_below


def reference_z(all_zs, target_z, missing_below, mode='mean'):
    """판정 기준 Z. mode='mean'이면 유효한 측정점(접촉 성공, 젠가 있음) 평균, 'fixed'면 target_z.
    유효한 점이 하나도 없으면 None."""
    if mode == 'fixed':
        return target_z
    valid = [z for z in all_zs if z is not None and not is_missing(z, target_z, missing_below)]
    return sum(valid) / len(valid) if valid else None


def within(dev, tolerance, inclusive=True):
    """편차가 허용 범위 안인가. inclusive=True면 |dev| == tolerance도 합격, False면 불합격."""
    return abs(dev) <= tolerance + EPS if inclusive else abs(dev) < tolerance - EPS


def classify_point(z, ref_z, tolerance, missing_below, target_z=None, inclusive=True):
    """한 측정점의 상태. z가 None이면 접촉 실패. MISSING은 target_z(없으면 ref_z) 기준.
    inclusive: 편차가 tolerance와 같을 때 합격으로 볼지 (judge.boundary_inclusive)."""
    if z is None:
        return PROBE_TIMEOUT
    if is_missing(z, ref_z if target_z is None else target_z, missing_below):
        return MISSING
    if within(z - ref_z, tolerance, inclusive):
        return PASS
    return STEP_FAIL


def judge_block(zs, ref_z, tolerance, missing_below, target_z=None, inclusive=True):
    """젠가 한 장의 측정점 Z 목록 → (상태, 최대 편차, 평균 편차, 점별 상태). 편차 = z - ref_z."""
    tz = ref_z if target_z is None else target_z
    if ref_z is None:   # 유효한 점이 하나도 없음 → MISSING/측정 실패만 남는다
        ref_z = tz
    states = [classify_point(z, ref_z, tolerance, missing_below, tz, inclusive) for z in zs]
    devs = [z - ref_z for z, s in zip(zs, states) if s in (PASS, STEP_FAIL)]
    worst = max(devs, key=abs) if devs else None
    mean = sum(devs) / len(devs) if devs else None
    if PROBE_TIMEOUT in states:
        status = PROBE_TIMEOUT      # 측정 실패는 합격·불합격으로 기록하지 않는다
    elif all(s == MISSING for s in states):
        status = MISSING            # 빈 칸 (SR-F13)
    elif all(s == PASS for s in states):
        status = PASS
    else:
        status = STEP_FAIL          # 한 점이라도 벗어나거나, 일부만 깊게 내려간 경우(기울어짐·걸림)
    return status, worst, mean, states
