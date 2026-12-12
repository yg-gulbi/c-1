"""검사 순서 실행. RobotIO 또는 FakeRobotIO를 받아 칸마다 접촉 측정하고 판정한다. ROS에 의존하지 않는다."""
import csv
import os
import time
from datetime import datetime

from paving_common.geometry import AreaFrame
from .layout import build_cells, inspect_order
from .decision import INSTALL_NOT_PLACED, PROBE_TIMEOUT
from .step_eval import (MISSING, PASS, STEP_FAIL, add_reason, block_tilt, cell_height, fail_reason, is_tilted,
                        judge_block, neighbor_eval, reference_z)

INSERT_FAIL = 'INSERT_FAIL'   # 두드려 넣기 실패: abort_force 초과 또는 max_rounds 해도 불합격 (시험계획 F12/P04)

CSV_FIELDS = ['time', 'cell_id', 'row', 'col', 'status', 'worst_dev_mm', 'mean_dev_mm',
              'z_points_mm', 'point_states', 'probe_reasons', 'ref_z_mm', 'target_z_mm', 'tolerance_mm',
              'missing_source', 'install_status', 'operator_action', 'accepted', 'note',
              'z_contact_points_mm', 'sink_points_mm', 'z_settled_points_mm', 'height_source',
              'tilt_mm', 'fail_reason',
              'repressed', 'repress_rounds', 'repress_taps', 'repress_peak_force_n',
              'z_before_points_mm', 'z_after_points_mm', 'repress_invalid_probe',
              'repress_over_force', 'insert_fail_reason', 'repress_detail',
              'neighbor_max_diff_mm', 'neighbor_detail']


class InspectionResults(list):
    """칸 결과 목록 + 중단 정보 (stopped, stop_reason). list 처럼 쓴다."""
    stopped = False
    stop_reason = None


def _probe_point(robot, x, y, tz, orient, p, decider, cell_id, point, max_retry, below_missing=True):
    """한 점 측정. 실패하면 decider에 묻는다 (retry / skip / stop).
    최저 높이까지 내려가도 아무것도 닿지 않으면(below_limit) 젠가가 없는 것으로 보고 묻지 않는다:
    z = 최저 높이를 돌려줘서 MISSING 으로 판정된다 (below_missing=False 면 예전처럼 측정 실패).
    반환: (z 또는 None, 이유 기록 'timeout>retry>contact' 식, stop 여부, 감지 순간 z 또는 None)."""
    chain, retries = [], 0
    z_limit = tz - p['search_depth']
    while True:
        r = robot.probe_z(x, y, tz + p['clear_above'], z_limit, orient, p)
        chain.append(r.reason)
        if r.ok:
            return r.z, '>'.join(chain), False, getattr(r, 'z_contact', None)
        if below_missing and r.reason == 'below_limit':
            return z_limit, '>'.join(chain), False, None
        if decider is None:
            return None, '>'.join(chain), False, None
        if retries >= max_retry:              # 재시도 한도 → 다시 묻지 않고 건너뜀
            chain.append('skip(retry_limit)')
            return None, '>'.join(chain), False, None
        choice = decider.decide(PROBE_TIMEOUT, cell_id, point)
        chain.append(choice)
        if choice == 'retry':
            retries += 1
            continue
        return None, '>'.join(chain), choice == 'stop', None


def height_of(z, z_contact, cfg):
    """판정에 쓸 Z. judge.height_source: contact(기본, 12-12) 면 닿는 순간 Z, 없으면(rest_contact 등) 멈춘 뒤 Z.
    settled 면 예전처럼 멈추고 settle_s 뒤 Z. (칼라스톤 위에서 측정 힘에 블록이 0.2~1 mm 눌리기 때문)"""
    if cfg['judge'].get('height_source', 'contact') == 'contact' and z_contact is not None:
        return z_contact
    return z


def _repress(robot, cell, zs, ref, frame, orient, cfg, res, nb=None):
    """불합격 칸을 톡톡 두드려 넣고 다시 잰다 (repress). res 를 고쳐 쓴다. 평균(ref)은 처음 값 그대로."""
    j, p, t = cfg['judge'], cfg['probe'], cfg.get('tap', {})
    tz, tol, incl = j['target_z'], j['tolerance'], j.get('boundary_inclusive', True)
    p = {**p, 'rest_below_z': tz - j['missing_below']}
    z_min = cfg.get('calibrate', {}).get('limit_z')
    jump = t.get('invalid_rise_mm', 1.0)     # 두드린 뒤 이보다 더 높아지면 잘못 잰 것으로 본다
    tilt_tol = j.get('tilt_tol_mm', 2.0)

    nb = nb or {}

    def neighbor_now(zs_, states_):
        # 이웃 검사 다시 (같은 ref, 이웃 높이는 최신 값). nb: heights, pos, tol, incl
        if not nb:
            return False, None, [], False
        nb['heights'][cell.cell_id] = cell_height(zs_, states_)
        return neighbor_eval(cell.cell_id, nb['heights'], nb['pos'], ref, nb['tol'], nb['incl'])

    def fixable(zs_, states_):
        # 두드려서 고칠 수 있나: 평균보다 tol 넘게 높은 점이 있거나, 기울어졌고 높은 점이 평균보다 위,
        # 또는 이웃보다 높아서 이웃 검사에 걸림
        valid = [z for z in zs_ if z is not None]
        if any(z - ref > tol for z in valid):
            return True
        nf, _, _, nhigher = neighbor_now(zs_, states_)
        if nf and nhigher:
            return True
        return is_tilted(block_tilt(zs_, states_), tilt_tol) and bool(valid) and max(valid) > ref
    res.update({'repressed': False, 'repress_rounds': 0, 'repress_taps': 0, 'repress_peak_force_n': 0.0,
                'repress_over_force': 0, 'insert_fail_reason': None, 'repress_detail': [],
                'z_before_points_mm': list(res['z_points_mm'])})
    if not fixable(zs, res['point_states']):  # 낮은 쪽만 벗어남 (꺼짐) → 두드려서는 못 고친다
        res['note'] = '꺼진 블록은 repress 불가 → replace 필요'
        res['z_after_points_mm'] = list(res['z_points_mm'])
        return
    cx, cy = frame.to_base(*cell.center_uv)
    travel = [cx, cy, tz + p['travel_z_above'], *orient]
    zs = list(zs)
    for rnd in range(1, int(t.get('max_rounds', 3)) + 1):
        i = max((k for k, z in enumerate(zs) if z is not None), key=lambda k: zs[k])   # 가장 높은 점
        x, y = frame.to_base(*cell.points_uv[i])
        robot.movel(travel, p['approach_vel'], p['approach_acc'])
        tr = robot.tap_down(x, y, zs[i], orient, t, z_min)
        res['repress_rounds'] = rnd
        res['repress_taps'] += tr.taps
        res['repress_over_force'] += getattr(tr, 'over_force', 0)
        res['repress_peak_force_n'] = round(max(res['repress_peak_force_n'], tr.peak_force), 2)
        z_prev = [None if z is None else round(z, 3) for z in zs]
        detail = f'{rnd}회차: {tr.taps}번 침, 최대 {tr.peak_force:.1f} N, 한계 초과 {getattr(tr, "over_force", 0)}번'
        if not tr.ok:
            robot.movel(travel, p['approach_vel'], p['approach_acc'])
            res['repress_detail'].append(f'{detail}, 중단 {tr.reason}')
            if tr.reason == 'abort_force':
                res['status'], res['insert_fail_reason'] = INSERT_FAIL, 'abort_force'
                res['note'] = (f'두드리기 {rnd}회차 전체 중단 힘 초과 '
                               f'({tr.peak_force:.1f} N > {t.get("abort_force_n", 80.0)} N)')
            else:
                res['note'] = f'두드리기 중단: {tr.reason}'
            break
        # 다시 측정 (같은 두 점). 두드리기 전보다 jump 넘게 높아졌으면 한 번 더 재고, 그래도면 무효 → 중단
        new, bad = [], False
        for k, uv in enumerate(cell.points_uv):
            px, py = frame.to_base(*uv)
            z_new = None
            for _ in range(2):
                r = robot.probe_z(px, py, tz + p['clear_above'], tz - p['search_depth'], orient, p)
                z_new = height_of(r.z, getattr(r, 'z_contact', None), cfg) if r.ok else None
                if z_new is None or zs[k] is None or z_new <= zs[k] + jump:
                    break
            if z_new is not None and zs[k] is not None and z_new > zs[k] + jump:
                bad = True
                res['note'] = (f'두드리기 {rnd}회차 뒤 {k}번 점이 {z_new:.2f} 로 전({zs[k]:.2f})보다 '
                               f'{z_new - zs[k]:.2f} mm 높게 재짐 → 측정 무효, 두드리기 중단')
                break
            new.append(z_new)
        robot.movel(travel, p['approach_vel'], p['approach_acc'])
        if bad:
            res['repress_detail'].append(f'{detail}, 재측정 무효')
            res['repress_invalid_probe'] = True       # 상태·높이는 두드리기 전 유효값(STEP_FAIL) 그대로
            break
        zs = new
        status, worst, mean, states = judge_block(zs, ref, tol, j['missing_below'], tz, incl, tilt_tol)
        tilt = block_tilt(zs, states)
        reason = fail_reason(states, tilt, tilt_tol) if status == STEP_FAIL else None
        nf, nmax, ndet, _ = neighbor_now(zs, states)
        if nf and status in (PASS, STEP_FAIL):
            status, reason = STEP_FAIL, add_reason(reason, 'neighbor')
        res.update({'status': status, 'point_states': states,
                    'tilt_mm': None if tilt is None else round(tilt, 3),
                    'fail_reason': reason,
                    'neighbor_max_diff_mm': None if nmax is None else round(nmax, 3), 'neighbor_detail': ndet,
                    'worst_dev_mm': None if worst is None else round(worst, 3),
                    'mean_dev_mm': None if mean is None else round(mean, 3),
                    'z_points_mm': [None if z is None else round(z, 3) for z in zs]})
        res['repress_detail'].append(f'{detail}, 높이 {z_prev} → {res["z_points_mm"]}, {status}')
        if status == PASS:
            res['repressed'] = True
            res['note'] = f'두드려 넣기 {rnd}회차에 합격'
            break
        if status != STEP_FAIL or not fixable(zs, states):
            res['note'] = f'두드리기 {rnd}회차 뒤 {status} (더 두드려도 못 고침)'
            break
    else:
        res['status'], res['insert_fail_reason'] = INSERT_FAIL, 'no_improve'
        res['note'] = f'두드려 넣기 {res["repress_rounds"]}회차까지 해도 불합격 → INSERT_FAIL'
    res['z_after_points_mm'] = list(res['z_points_mm'])


def run_inspection(robot, cfg, cell_ids=None, on_result=None, should_stop=lambda: False, on_measured=None,
                   decider=None, install_status=None, on_cell_start=None):
    """cell_ids가 None이면 전체 칸. 결과 목록(InspectionResults)을 돌려준다.
    판정 기준은 측정한 칸들의 측정점 평균이라, 판정(on_result)은 모든 칸을 잰 뒤에 나온다.
    on_measured(cell_id, zs)는 칸을 잴 때마다 불린다(진행 표시용).
    decider: 작업자 선택 (decision.Decider). None이면 묻지 않는다(기존 동작).
    install_status: {cell_id: 'PLACED'|'FAILED'|'SKIPPED'}. FAILED/SKIPPED 칸은 재지 않고 MISSING(install).
    on_cell_start(cell_id): 칸을 재기 시작할 때 (HMI current 표시용)."""
    frame = AreaFrame(tuple(cfg['area']['origin_xy']), tuple(cfg['area']['x_axis_point_xy']))
    orient = list(cfg['area']['tool_orient'])
    j, p = cfg['judge'], cfg['probe']
    max_retry = int(cfg.get('decision', {}).get('max_probe_retry', 2))
    install_status = install_status or {}
    tz = j['target_z']
    p = {**p, 'rest_below_z': tz - j['missing_below']}   # 이보다 위에서 힘 없이 끝나면 early_stop (측정 실패)
    size = cfg['area'].get('size_uv')
    cells = inspect_order(build_cells(cfg['layout'], tuple(size) if size else None), cfg['layout']['cols'])
    if cell_ids is not None:
        cells = [c for c in cells if c.cell_id in set(cell_ids)]
    out = InspectionResults()

    # 1) 모든 칸 측정 (판정은 전체 평균이 나온 뒤에 한다)
    measured = []
    z_contact, settled = {}, {}               # 칸 → 감지 순간 Z / 멈춘 뒤 Z 목록 (판정 Z 는 judge.height_source 로 고름)
    for cell in cells:
        if should_stop():
            out.stopped, out.stop_reason = True, 'shutdown'
            break
        ist = install_status.get(cell.cell_id)
        if ist in INSTALL_NOT_PLACED:         # 설치 실패·건너뜀 → 재지 않는다
            measured.append((cell, None, [f'install_{ist}'] * len(cell.points_uv),
                             datetime.now().isoformat(timespec='milliseconds')))
            continue
        if on_cell_start:
            on_cell_start(cell.cell_id)
        cx, cy = frame.to_base(*cell.center_uv)
        robot.movel([cx, cy, tz + p['travel_z_above'], *orient], p['approach_vel'], p['approach_acc'])
        zs, reasons, stop, zc, zz = [], [], False, [], []
        for i, uv in enumerate(cell.points_uv):
            x, y = frame.to_base(*uv)
            z, why, stop, z_hit = _probe_point(robot, x, y, tz, orient, p, decider, cell.cell_id, i, max_retry,
                                        p.get('below_limit_as_missing', True))
            zs.append(height_of(z, z_hit, cfg))
            zz.append(z)
            zc.append(z_hit)
            reasons.append(why)
            if stop:
                break
        robot.movel([cx, cy, tz + p['travel_z_above'], *orient], p['approach_vel'], p['approach_acc'])
        if stop:                              # 중단한 칸은 판정하지 않는다
            out.stopped = True
            out.stop_reason = f'operator_stop: 칸 {cell.cell_id} 측정 실패에서 중단'
            break
        if on_measured:
            on_measured(cell.cell_id, zs)
        measured.append((cell, zs, reasons, datetime.now().isoformat(timespec='milliseconds')))
        z_contact[cell.cell_id] = zc
        settled[cell.cell_id] = zz

    # 2) 기준 Z = 유효한 측정점 평균 (judge.reference: fixed 이면 target_z). 설치 안 된 칸은 빠진다
    tilt_tol = j.get('tilt_tol_mm', 2.0)
    ref = reference_z([z for _, zs, _, _ in measured if zs for z in zs], tz, j['missing_below'],
                      j.get('reference', 'mean'))

    # 3) 칸별 판정 → STEP_FAIL이면 작업자 선택 → 발행
    asking = decider is not None and not out.stopped   # 측정 중 중단했으면 더 묻지 않는다
    judged = []
    for cell, zs, reasons, t in measured:
        ist = install_status.get(cell.cell_id)
        if zs is None:
            status, worst, mean, states = MISSING, None, None, [MISSING] * len(cell.points_uv)
            zs, src = [None] * len(cell.points_uv), 'install'
        else:
            status, worst, mean, states = judge_block(zs, ref, j['tolerance'], j['missing_below'], tz,
                                                      j.get('boundary_inclusive', True), tilt_tol)
            src = 'probe' if status == MISSING else None
        tilt = block_tilt(zs, states)
        res = {
            'time': t,
            'cell_id': cell.cell_id, 'row': cell.row, 'col': cell.col, 'status': status,
            'worst_dev_mm': None if worst is None else round(worst, 3),
            'mean_dev_mm': None if mean is None else round(mean, 3),
            'z_points_mm': [None if z is None else round(z, 3) for z in zs],
            'tilt_mm': None if tilt is None else round(tilt, 3),
            'fail_reason': fail_reason(states, tilt, tilt_tol) if status == STEP_FAIL else None,
            'point_states': states, 'probe_reasons': reasons,
            'z_contact_points_mm': [None if z is None else round(z, 3) for z in z_contact.get(cell.cell_id, [None] * len(zs))],
            'sink_points_mm': [None if (a is None or b is None) else round(a - b, 3)
                               for a, b in zip(z_contact.get(cell.cell_id, [None] * len(zs)),
                                               settled.get(cell.cell_id, [None] * len(zs)))],
            'z_settled_points_mm': [None if z is None else round(z, 3)
                                    for z in settled.get(cell.cell_id, [None] * len(zs))],
            'height_source': j.get('height_source', 'contact'),
            'ref_z_mm': None if ref is None else round(ref, 3),
            'target_z_mm': tz, 'tolerance_mm': j['tolerance'],
            'missing_source': src, 'install_status': ist,
            'operator_action': None, 'accepted': False, 'note': None,
            'repressed': False, 'repress_rounds': 0, 'repress_taps': 0, 'repress_peak_force_n': None,
            'z_before_points_mm': None, 'z_after_points_mm': None, 'repress_invalid_probe': False,
            'repress_over_force': 0, 'insert_fail_reason': None, 'repress_detail': [],
            'neighbor_max_diff_mm': None, 'neighbor_detail': [],
        }
        judged.append((cell, zs, states, res))

    # 3-1) 이웃 칸 높이차 (judge.neighbor_tol_mm, 0/None 이면 끔). 위치(pr, pc) 기준 상하좌우, 이번에 잰 칸끼리만
    ntol = j.get('neighbor_tol_mm', 2.0)
    nb = {'heights': {c.cell_id: cell_height(z, s) for c, z, s, _ in judged},
          'pos': {c.cell_id: (c.pr, c.pc) for c, _, _, _ in judged},
          'tol': ntol, 'incl': j.get('boundary_inclusive', True)}
    for cell, zs, states, res in judged:
        nf, nmax, ndet, nhigher = neighbor_eval(cell.cell_id, nb['heights'], nb['pos'], ref, ntol, nb['incl'])
        res['neighbor_max_diff_mm'] = None if nmax is None else round(nmax, 3)
        res['neighbor_detail'] = ndet
        if nf and res['status'] in (PASS, STEP_FAIL):
            res['status'] = STEP_FAIL
            res['fail_reason'] = add_reason(res['fail_reason'], 'neighbor')

    # 3-2) STEP_FAIL 이면 작업자 선택 → 발행
    for cell, zs, states, res in judged:
        status = res['status']
        if status == STEP_FAIL and asking:
            choice = decider.decide(STEP_FAIL, cell.cell_id, info={
                'value': res['worst_dev_mm'], 'limit': j['tolerance'], 'reason': res.get('fail_reason')})
            if choice == 'stop':
                asking = False
                out.stopped = True
                out.stop_reason = out.stop_reason or f'operator_stop: 칸 {cell.cell_id} 불합격에서 중단'
                res['operator_action'] = 'stop'
            else:
                res['operator_action'] = choice
                if choice == 'repress':
                    _repress(robot, cell, zs, ref, frame, orient, cfg, res, nb)
                elif choice == 'replace':
                    res['note'] = '빼고 다시 설치 요청 (설치 쪽 처리 필요)'
                elif choice == 'accept':
                    res['accepted'] = True
                    res['note'] = '작업자 승인'
        out.append(res)
        if on_result:
            on_result(res)
    return out


def summarize(results):
    s = {k: 0 for k in ('PASS', 'STEP_FAIL', 'MISSING', 'PROBE_TIMEOUT', INSERT_FAIL)}
    for r in results:
        s[r['status']] += 1
    devs = [abs(r['worst_dev_mm']) for r in results if r['worst_dev_mm'] is not None and r['status'] != 'MISSING']
    s['inspected'] = len(results)
    s['ref_z_mm'] = results[0]['ref_z_mm'] if results else None
    s['max_abs_dev_mm'] = max(devs) if devs else None
    s['stopped'] = getattr(results, 'stopped', False)
    s['stop_reason'] = getattr(results, 'stop_reason', None)
    acts = {}
    for r in results:
        a = r.get('operator_action')
        if a:
            acts.setdefault(a, []).append(r['cell_id'])
    s['operator_actions'] = {a: len(c) for a, c in acts.items()}
    s['operator_action_cells'] = acts
    s['missing_install'] = sum(1 for r in results if r.get('missing_source') == 'install')
    sinks = [v for r in results for v in (r.get('sink_points_mm') or []) if v is not None]
    s['max_sink_mm'] = max(sinks) if sinks else None    # 감지 순간 Z - 멈춘 뒤 Z 의 최댓값 (기록용)
    s['repressed_cells'] = [r['cell_id'] for r in results if r.get('repressed')]
    return s


def write_csv(results, csv_dir):
    d = os.path.expanduser(csv_dir)
    os.makedirs(d, exist_ok=True)
    path = os.path.join(d, time.strftime('inspect_%Y%m%d_%H%M%S.csv'))
    with open(path, 'w', newline='', encoding='utf-8-sig') as f:  # 엑셀에서 한글이 깨지지 않게
        w = csv.DictWriter(f, fieldnames=CSV_FIELDS)
        w.writeheader()
        for r in results:
            w.writerow({k: (';'.join(map(str, r.get(k))) if isinstance(r.get(k), list) else r.get(k)) for k in CSV_FIELDS})
    return path
