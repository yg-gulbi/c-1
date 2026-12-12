"""측정값 판정 (SR-F11~F13).

합격 기준 (2026-12-11 팀 결정): 모든 칸을 잰 뒤 측정점 Z 평균(ref_z)을 기준으로,
각 측정점이 ref_z ± tolerance 안이면 합격. 고정 target_z는 측정 높이 계산과
MISSING(젠가 없음) 판정에만 쓴다. MISSING·측정 실패 점은 평균에서 뺀다.
기울기 (12-12 추가): 같은 칸의 유효한 두 점 Z 차이가 tilt_tol 보다 크면 STEP_FAIL.
평균 기준만으로는 평균이 두 점 사이에 있을 때 기울어진 블록을 못 잡기 때문.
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


def block_tilt(zs, states):
    """칸 안 기울기 = 유효한(PASS/STEP_FAIL) 점들의 Z 최대 - 최소. 유효한 점이 2개 미만이면 None."""
    v = [z for z, s in zip(zs, states) if s in (PASS, STEP_FAIL)]
    return max(v) - min(v) if len(v) >= 2 else None


def is_tilted(tilt, tilt_tol):
    """tilt_tol 이 None/0 이면 기울기 판정 안 함."""
    return bool(tilt_tol) and tilt is not None and tilt > tilt_tol + EPS


def fail_reason(states, tilt, tilt_tol):
    """STEP_FAIL 사유: 'step'(평균 편차 초과) | 'tilt'(칸 안 기울기) | 'step+tilt' | None."""
    step = STEP_FAIL in states
    tilt_f = is_tilted(tilt, tilt_tol)
    if step and tilt_f:
        return 'step+tilt'
    return 'step' if step else ('tilt' if tilt_f else None)


def judge_block(zs, ref_z, tolerance, missing_below, target_z=None, inclusive=True, tilt_tol=None):
    """젠가 한 장의 측정점 Z 목록 → (상태, 최대 편차, 평균 편차, 점별 상태). 편차 = z - ref_z.
    tilt_tol: 유효한 두 점 차이가 이보다 크면 STEP_FAIL (None/0 이면 안 봄)."""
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
        status = STEP_FAIL if is_tilted(block_tilt(zs, states), tilt_tol) else PASS
    else:
        status = STEP_FAIL          # 한 점이라도 벗어나거나, 일부만 깊게 내려간 경우(기울어짐·걸림)
    return status, worst, mean, states


# ---- 이웃 칸 높이차 (12-12 추가) ----
def cell_height(zs, states):
    """칸 높이 = 유효한(PASS/STEP_FAIL) 점들의 평균. 없으면 None (MISSING·측정 실패 칸은 이웃 비교에서 빠진다)."""
    v = [z for z, s in zip(zs, states) if s in (PASS, STEP_FAIL)]
    return sum(v) / len(v) if v else None


def neighbors_of(cid, pos):
    """pos: {칸 번호: (pr, pc)} 위치 기준 줄·칸. 상하좌우 4방향 이웃 칸 번호 (대각선 제외)."""
    r, c = pos[cid]
    want = {(r - 1, c), (r + 1, c), (r, c - 1), (r, c + 1)}
    return sorted(k for k, rc in pos.items() if rc in want)


def neighbor_eval(cid, heights, pos, ref, tol, inclusive=True):
    """한 칸의 이웃 검사 → (불합격 여부, 최대 높이차, 기록 목록, 이웃보다 높아서 걸렸는가).
    차이가 tol 을 넘는 이웃 쌍에서 기준(ref)에서 더 먼 칸만 불합격 (같으면 높은 칸).
    heights 값이 None 인 칸(빈칸·측정 실패·이번에 안 잰 칸)은 비교하지 않는다. tol 이 None/0 이면 검사 안 함."""
    h = heights.get(cid)
    if h is None:
        return False, None, [], False
    diffs, fail, detail, higher = [], False, [], False
    for n in neighbors_of(cid, pos):
        hn = heights.get(n)
        if hn is None:
            continue
        d = abs(h - hn)
        diffs.append(d)
        if not tol or within(d, tol, inclusive):
            continue
        me, other = abs(h - ref), abs(hn - ref)
        if me > other + EPS or (abs(me - other) <= EPS and h > hn):
            fail = True
            higher = higher or h > hn
            detail.append(f'칸 {n}과 {d:.2f} mm')
    return fail, (max(diffs) if diffs else None), detail, higher


def add_reason(reason, extra):
    """'step' + 'neighbor' → 'step+neighbor'. reason 이 None 이면 extra."""
    if not reason:
        return extra
    return reason if extra in reason.split('+') else f'{reason}+{extra}'
