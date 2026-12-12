import csv
import json
import os
import sys

import pytest

from paving_common.fake_robot import FakeRobotIO
from paving_inspect.decision import (AutoDecider, TerminalDecider, make_decider, make_question, parse_answer,
                                     parse_install_result)
from paving_inspect.inspector import run_inspection, summarize, write_csv

sys.path.insert(0, os.path.dirname(__file__))
from test_inspector_fake import CFG, WS, make_surface  # noqa: E402

# 두 칸이 높아도 불합격이 나도록 허용값을 줄인 설정 (평균 120.5, 높은 칸 편차 +1.0)
TIGHT = {**CFG, 'judge': {**CFG['judge'], 'tolerance': 0.5}}


def flaky_surface(base, fail_first_n, cells_fail=None):
    """처음 fail_first_n 번의 측정은 접촉 실패(None), 그다음부터 base(x, y)."""
    n = {'calls': 0}

    def surface(x, y):
        n['calls'] += 1
        if n['calls'] <= fail_first_n:
            return None
        return base(x, y)
    return surface


# ---------- 메시지 ----------
def test_question_and_answer_format():
    assert make_question('STEP_FAIL', 3) == {'type': 'need_decision', 'alarm': 'STEP_FAIL', 'cell_id': 3,
                                             'options': ['repress', 'replace', 'accept', 'stop']}
    q = make_question('PROBE_TIMEOUT', 3, 0)
    assert q['point'] == 0 and q['options'] == ['retry', 'skip', 'stop']
    ok = json.dumps({'cmd': 'inspect_decision', 'cell_id': 3, 'alarm': 'STEP_FAIL', 'choice': 'repress'})
    assert parse_answer(ok, 3, 'STEP_FAIL') == 'repress'
    assert parse_answer(ok, 4, 'STEP_FAIL') is None                     # 다른 칸
    assert parse_answer(ok, 3, 'PROBE_TIMEOUT') is None                 # 다른 알람
    assert parse_answer('{"cmd": "inspect_decision", "cell_id": 3, "alarm": "STEP_FAIL", "choice": "retry"}',
                        3, 'STEP_FAIL') is None                         # 선택지에 없음
    assert parse_answer('not json', 3, 'STEP_FAIL') is None
    assert parse_answer('{"cmd": "start"}', 3, 'STEP_FAIL') is None


def test_install_result_parse():
    assert parse_install_result('{"cell_id": 3, "status": "FAILED"}') == (3, 'FAILED')
    assert parse_install_result('{"cell_id": "5", "status": "PLACED"}') == (5, 'PLACED')
    assert parse_install_result('{"cell_id": 3, "status": "BROKEN"}') is None
    assert parse_install_result('{"status": "FAILED"}') is None


def test_terminal_decider_retries_bad_input_and_eof():
    answers = iter(['9', 'abc', '2'])
    out = []
    d = TerminalDecider(input_fn=lambda _: next(answers), print_fn=out.append)
    assert d.decide('STEP_FAIL', 3) == 'replace'
    assert sum('잘못된 입력' in s for s in out) == 2

    def eof(_):
        raise EOFError
    assert TerminalDecider(on_timeout='skip', input_fn=eof, print_fn=lambda s: None).decide(
        'PROBE_TIMEOUT', 3, 0) == 'skip'
    # on_timeout 이 그 알람의 선택지에 없으면 stop
    assert TerminalDecider(on_timeout='skip', input_fn=eof, print_fn=lambda s: None).decide(
        'STEP_FAIL', 3) == 'stop'


def test_make_decider():
    assert isinstance(make_decider({'source': 'auto'}), AutoDecider)
    assert isinstance(make_decider({}, 'terminal'), TerminalDecider)
    assert make_decider({}, 'topic') is None
    with pytest.raises(ValueError):
        make_decider({}, 'phone')


def test_on_question_hook():
    d = AutoDecider({'STEP_FAIL': 'accept'})
    seen = []
    d.on_question = seen.append
    assert d.decide('STEP_FAIL', 2) == 'accept'
    assert seen == [make_question('STEP_FAIL', 2)]


# ---------- 검사 흐름 ----------
def test_no_decider_keeps_old_behaviour():
    res = run_inspection(FakeRobotIO(WS, make_surface(raised={2}, timeout={11})), CFG)
    by = {r['cell_id']: r for r in res}
    assert by[2]['status'] == 'STEP_FAIL' and by[2]['operator_action'] is None
    assert by[11]['status'] == 'PROBE_TIMEOUT' and by[11]['probe_reasons'] == ['timeout', 'timeout']
    assert summarize(res)['stopped'] is False


def test_probe_retry_then_success():
    d = AutoDecider({'PROBE_TIMEOUT': 'retry'})
    robot = FakeRobotIO(WS, flaky_surface(make_surface(), fail_first_n=1))
    res = run_inspection(robot, CFG, decider=d)
    assert d.asked == [('PROBE_TIMEOUT', 1, 0)]
    first = next(r for r in res if r['cell_id'] == 1)
    assert first['status'] == 'PASS' and first['probe_reasons'][0] == 'timeout>retry>contact'
    assert all(r['status'] == 'PASS' for r in res)


def test_probe_retry_limit_then_skip():
    d = AutoDecider({'PROBE_TIMEOUT': 'retry'})
    cfg = {**CFG, 'decision': {'max_probe_retry': 2}}
    res = run_inspection(FakeRobotIO(WS, make_surface(timeout={11})), cfg, decider=d, cell_ids=[11])
    # 점마다 2번 재시도 후 묻지 않고 skip
    assert len(d.asked) == 4
    assert res[0]['status'] == 'PROBE_TIMEOUT'
    assert res[0]['probe_reasons'][0] == 'timeout>retry>timeout>retry>timeout>skip(retry_limit)'


def test_probe_skip():
    d = AutoDecider({'PROBE_TIMEOUT': 'skip'})
    res = run_inspection(FakeRobotIO(WS, make_surface(timeout={11})), CFG, decider=d)
    by = {r['cell_id']: r for r in res}
    assert by[11]['status'] == 'PROBE_TIMEOUT' and by[11]['probe_reasons'] == ['timeout>skip', 'timeout>skip']
    assert len(res) == 12 and summarize(res)['stopped'] is False


def test_probe_stop_ends_measurement():
    d = AutoDecider({'PROBE_TIMEOUT': 'stop', 'STEP_FAIL': 'accept'})
    robot = FakeRobotIO(WS, make_surface(raised={2}, timeout={11}))
    res = run_inspection(robot, CFG, decider=d)
    ids = [r['cell_id'] for r in res]
    assert 11 not in ids and 12 not in ids and len(ids) == 10    # 순서 … 9, 10, 11(중단) → 12 측정 안 함
    s = summarize(res)
    assert s['stopped'] is True and '칸 11' in s['stop_reason']
    # 중단 뒤에는 STEP_FAIL 질문도 하지 않는다
    assert ('STEP_FAIL', 2, None) not in d.asked


def test_step_fail_accept_and_repress_recorded(tmp_path):
    d = AutoDecider({'STEP_FAIL': ['accept', 'repress']})
    res = run_inspection(FakeRobotIO(WS, make_surface(raised={2, 6})), TIGHT, decider=d)
    by = {r['cell_id']: r for r in res}
    assert by[2]['status'] == 'STEP_FAIL' and by[2]['operator_action'] == 'accept' and by[2]['accepted'] is True
    # 가짜 표면은 두드려도 안 내려감 → 3회차까지 하고 불합격 유지
    assert by[6]['status'] == 'INSERT_FAIL' and by[6]['operator_action'] == 'repress' and by[6]['accepted'] is False
    assert by[6]['repress_rounds'] == 3 and by[6]['repress_taps'] == 15 and '3회차' in by[6]['note']
    s = summarize(res)
    assert s['operator_actions'] == {'accept': 1, 'repress': 1}
    assert s['operator_action_cells'] == {'accept': [2], 'repress': [6]}
    rows = {r['cell_id']: r for r in csv.DictReader(open(write_csv(res, str(tmp_path)), encoding='utf-8-sig'))}
    assert rows['6']['operator_action'] == 'repress' and rows['2']['accepted'] == 'True'
    assert rows['6']['repress_rounds'] == '3'


def test_step_fail_stop_ends_questions():
    d = AutoDecider({'STEP_FAIL': 'stop'})
    res = run_inspection(FakeRobotIO(WS, make_surface(raised={2, 6})), TIGHT, decider=d)
    assert d.asked == [('STEP_FAIL', 2, None)]
    by = {r['cell_id']: r for r in res}
    assert by[2]['operator_action'] == 'stop' and by[6]['operator_action'] is None
    assert len(res) == 12 and summarize(res)['stopped'] is True


def test_result_published_after_decision():
    d = AutoDecider({'STEP_FAIL': 'replace'})
    seen = []
    run_inspection(FakeRobotIO(WS, make_surface(raised={2})), CFG, decider=d,
                   on_result=lambda r: seen.append((r['cell_id'], r['operator_action'])))
    assert (2, 'replace') in seen


def test_install_failed_cell_not_measured():
    robot = FakeRobotIO(WS, make_surface())
    res = run_inspection(robot, CFG, install_status={3: 'FAILED', 5: 'SKIPPED', 4: 'PLACED'})
    by = {r['cell_id']: r for r in res}
    assert by[3]['status'] == 'MISSING' and by[3]['missing_source'] == 'install' and by[3]['install_status'] == 'FAILED'
    assert by[5]['missing_source'] == 'install' and by[5]['install_status'] == 'SKIPPED'
    assert by[4]['status'] == 'PASS' and by[4]['install_status'] == 'PLACED' and by[4]['missing_source'] is None
    assert summarize(res)['missing_install'] == 2
    probed = {(e[1], e[2]) for e in robot.log if e[0] == 'probe'}
    assert len(probed) == 20                       # 12칸 중 2칸 빼고 10칸 × 2점


def test_probe_missing_source():
    res = run_inspection(FakeRobotIO(WS, make_surface(missing={7})), CFG)
    by = {r['cell_id']: r for r in res}
    assert by[7]['status'] == 'MISSING' and by[7]['missing_source'] == 'probe'


def test_below_limit_is_missing_without_question():
    # 칸 5 첫 점은 바닥(105, 젠가 없음), 두 번째 점은 최저 높이(95)보다 깊음 → below_limit → MISSING, 질문 없음
    base = make_surface()
    from paving_common.geometry import AreaFrame
    from paving_inspect.layout import build_cells
    frame = AreaFrame((400.0, -150.0), (700.0, -150.0))
    c5 = next(c for c in build_cells(CFG['layout']) if c.cell_id == 5)
    p0, p1 = [tuple(round(v, 3) for v in frame.to_base(*uv)) for uv in c5.points_uv]

    def surface(x, y):
        k = (round(x, 3), round(y, 3))
        if k == p0:
            return 105.0
        if k == p1:
            return 50.0                     # 최저 95 아래 → below_limit
        return base(x, y)
    d = AutoDecider({'PROBE_TIMEOUT': 'stop'})
    res = run_inspection(FakeRobotIO(WS, surface), CFG, decider=d)
    by = {r['cell_id']: r for r in res}
    assert d.asked == []
    assert by[5]['status'] == 'MISSING' and by[5]['missing_source'] == 'probe'
    assert by[5]['probe_reasons'] == ['contact', 'below_limit'] and by[5]['z_points_mm'] == [105.0, 95.0]
    assert summarize(res)['ref_z_mm'] == pytest.approx(120.3)     # 평균에서 빠짐
    # 설정으로 끄면 예전처럼 측정 실패로 묻는다
    off = {**CFG, 'probe': {**CFG['probe'], 'below_limit_as_missing': False}}
    d = AutoDecider({'PROBE_TIMEOUT': 'skip'})
    by = {r['cell_id']: r for r in run_inspection(FakeRobotIO(WS, surface), off, decider=d)}
    assert d.asked == [('PROBE_TIMEOUT', 5, 1)] and by[5]['status'] == 'PROBE_TIMEOUT'
