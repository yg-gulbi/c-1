"""검사 순서 실행. RobotIO 또는 FakeRobotIO를 받아 칸마다 접촉 측정하고 판정한다. ROS에 의존하지 않는다."""
import csv
import os
import time
from datetime import datetime

from paving_common.geometry import AreaFrame
from .layout import build_cells, inspect_order
from .decision import INSTALL_NOT_PLACED, PROBE_TIMEOUT
from .step_eval import MISSING, PASS, STEP_FAIL, judge_block, reference_z

INSERT_FAIL = 'INSERT_FAIL'   # 두드리다 힘 한계 초과 (시험계획 F12/P04)

CSV_FIELDS = ['time', 'cell_id', 'row', 'col', 'status', 'worst_dev_mm', 'mean_dev_mm',
              'z_points_mm', 'point_states', 'probe_reasons', 'ref_z_mm', 'target_z_mm', 'tolerance_mm',
              'missing_source', 'install_status', 'operator_action', 'accepted', 'note',
              'z_contact_points_mm', 'sink_points_mm',
              'repressed', 'repress_rounds', 'repress_taps', 'repress_peak_force_n',
              'z_before_points_mm', 'z_after_points_mm']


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


def _repress(robot, cell, zs, ref, frame, orient, cfg, res):
    """불합격 칸을 톡톡 두드려 넣고 다시 잰다 (repress). res 를 고쳐 쓴다. 평균(ref)은 처음 값 그대로."""
    j, p, t = cfg['judge'], cfg['probe'], cfg.get('tap', {})
    tz, tol, incl = j['target_z'], j['tolerance'], j.get('boundary_inclusive', True)
    z_min = cfg.get('calibrate', {}).get('limit_z')
    res.update({'repressed': False, 'repress_rounds': 0, 'repress_taps': 0, 'repress_peak_force_n': 0.0,
                'z_before_points_mm': list(res['z_points_mm'])})
    high = [i for i, z in enumerate(zs) if z is not None and z - ref > tol]
    if not high:                              # 낮은 쪽만 벗어남 (꺼짐) → 두드려서는 못 고친다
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
        res['repress_peak_force_n'] = round(max(res['repress_peak_force_n'], tr.peak_force), 2)
        if not tr.ok:
            robot.movel(travel, p['approach_vel'], p['approach_acc'])
            if tr.reason == 'over_force':
                res['status'] = INSERT_FAIL
                res['note'] = f'두드리기 {rnd}회차 힘 한계 초과 ({tr.peak_force:.1f} N > {t.get("max_force_n", 30.0)} N)'
            else:
                res['note'] = f'두드리기 중단: {tr.reason}'
            break
        # 다시 측정 (같은 두 점)
        new = []
        for uv in cell.points_uv:
            px, py = frame.to_base(*uv)
            r = robot.probe_z(px, py, tz + p['clear_above'], tz - p['search_depth'], orient, p)
            new.append(r.z if r.ok else None)
        robot.movel(travel, p['approach_vel'], p['approach_acc'])
        zs = new
        status, worst, mean, states = judge_block(zs, ref, tol, j['missing_below'], tz, incl)
        res.update({'status': status, 'point_states': states,
                    'worst_dev_mm': None if worst is None else round(worst, 3),
                    'mean_dev_mm': None if mean is None else round(mean, 3),
                    'z_points_mm': [None if z is None else round(z, 3) for z in zs]})
        if status == PASS:
            res['repressed'] = True
            res['note'] = f'두드려 넣기 {rnd}회차에 합격'
            break
        if status != STEP_FAIL or not any(z is not None and z - ref > tol for z in zs):
            res['note'] = f'두드리기 {rnd}회차 뒤 {status} (더 두드려도 못 고침)'
            break
    else:
        res['note'] = f'두드려 넣기 {res["repress_rounds"]}회차까지 해도 불합격'
    res['z_after_points_mm'] = list(res['z_points_mm'])


def run_inspection(robot, cfg, cell_ids=None, on_result=None, should_stop=lambda: False, on_measured=None,
                   decider=None, install_status=None):
    """cell_ids가 None이면 전체 칸. 결과 목록(InspectionResults)을 돌려준다.
    판정 기준은 측정한 칸들의 측정점 평균이라, 판정(on_result)은 모든 칸을 잰 뒤에 나온다.
    on_measured(cell_id, zs)는 칸을 잴 때마다 불린다(진행 표시용).
    decider: 작업자 선택 (decision.Decider). None이면 묻지 않는다(기존 동작).
    install_status: {cell_id: 'PLACED'|'FAILED'|'SKIPPED'}. FAILED/SKIPPED 칸은 재지 않고 MISSING(install)."""
    frame = AreaFrame(tuple(cfg['area']['origin_xy']), tuple(cfg['area']['x_axis_point_xy']))
    orient = list(cfg['area']['tool_orient'])
    j, p = cfg['judge'], cfg['probe']
    max_retry = int(cfg.get('decision', {}).get('max_probe_retry', 2))
    install_status = install_status or {}
    tz = j['target_z']
    size = cfg['area'].get('size_uv')
    cells = inspect_order(build_cells(cfg['layout'], tuple(size) if size else None), cfg['layout']['cols'])
    if cell_ids is not None:
        cells = [c for c in cells if c.cell_id in set(cell_ids)]
    out = InspectionResults()

    # 1) 모든 칸 측정 (판정은 전체 평균이 나온 뒤에 한다)
    measured = []
    z_contact = {}                            # 칸 → 감지 순간 Z 목록 (기록용, 판정에는 안 씀)
    for cell in cells:
        if should_stop():
            out.stopped, out.stop_reason = True, 'shutdown'
            break
        ist = install_status.get(cell.cell_id)
        if ist in INSTALL_NOT_PLACED:         # 설치 실패·건너뜀 → 재지 않는다
            measured.append((cell, None, [f'install_{ist}'] * len(cell.points_uv),
                             datetime.now().isoformat(timespec='milliseconds')))
            continue
        cx, cy = frame.to_base(*cell.center_uv)
        robot.movel([cx, cy, tz + p['travel_z_above'], *orient], p['approach_vel'], p['approach_acc'])
        zs, reasons, stop, zc = [], [], False, []
        for i, uv in enumerate(cell.points_uv):
            x, y = frame.to_base(*uv)
            z, why, stop, z_hit = _probe_point(robot, x, y, tz, orient, p, decider, cell.cell_id, i, max_retry,
                                        p.get('below_limit_as_missing', True))
            zs.append(z)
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

    # 2) 기준 Z = 유효한 측정점 평균 (judge.reference: fixed 이면 target_z). 설치 안 된 칸은 빠진다
    ref = reference_z([z for _, zs, _, _ in measured if zs for z in zs], tz, j['missing_below'],
                      j.get('reference', 'mean'))

    # 3) 칸별 판정 → STEP_FAIL이면 작업자 선택 → 발행
    asking = decider is not None and not out.stopped   # 측정 중 중단했으면 더 묻지 않는다
    for cell, zs, reasons, t in measured:
        ist = install_status.get(cell.cell_id)
        if zs is None:
            status, worst, mean, states = MISSING, None, None, [MISSING] * len(cell.points_uv)
            zs, src = [None] * len(cell.points_uv), 'install'
        else:
            status, worst, mean, states = judge_block(zs, ref, j['tolerance'], j['missing_below'], tz,
                                                      j.get('boundary_inclusive', True))
            src = 'probe' if status == MISSING else None
        res = {
            'time': t,
            'cell_id': cell.cell_id, 'row': cell.row, 'col': cell.col, 'status': status,
            'worst_dev_mm': None if worst is None else round(worst, 3),
            'mean_dev_mm': None if mean is None else round(mean, 3),
            'z_points_mm': [None if z is None else round(z, 3) for z in zs],
            'point_states': states, 'probe_reasons': reasons,
            'z_contact_points_mm': [None if z is None else round(z, 3) for z in z_contact.get(cell.cell_id, [None] * len(zs))],
            'sink_points_mm': [None if (a is None or b is None) else round(a - b, 3)
                               for a, b in zip(z_contact.get(cell.cell_id, [None] * len(zs)), zs)],
            'ref_z_mm': None if ref is None else round(ref, 3),
            'target_z_mm': tz, 'tolerance_mm': j['tolerance'],
            'missing_source': src, 'install_status': ist,
            'operator_action': None, 'accepted': False, 'note': None,
            'repressed': False, 'repress_rounds': 0, 'repress_taps': 0, 'repress_peak_force_n': None,
            'z_before_points_mm': None, 'z_after_points_mm': None,
        }
        if status == STEP_FAIL and asking:
            choice = decider.decide(STEP_FAIL, cell.cell_id)
            if choice == 'stop':
                asking = False
                out.stopped = True
                out.stop_reason = out.stop_reason or f'operator_stop: 칸 {cell.cell_id} 불합격에서 중단'
                res['operator_action'] = 'stop'
            else:
                res['operator_action'] = choice
                if choice == 'repress':
                    _repress(robot, cell, zs, ref, frame, orient, cfg, res)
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
