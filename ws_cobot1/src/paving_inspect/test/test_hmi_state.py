"""HMI 연동 상태 (/paving/inspect_result) 와 요청·답 해석."""
import json

from paving_common.fake_robot import FakeRobotIO
from paving_common.geometry import AreaFrame

from paving_inspect import hmi_state as H
from paving_inspect.decision import AutoDecider
from paving_inspect.inspector import run_inspection
from paving_inspect import topics

from paving_inspect.layout import build_cells

from test_inspector_fake import CFG, WS


def test_topic_names_follow_hmi_rule():
    assert topics.INSPECT_REQ_TOPIC == '/paving/inspect_request'
    assert topics.INSPECT_TOPIC == '/paving/inspect_result'
    assert topics.INSPECT_DECISION_TOPIC == '/paving/inspect_decision'
    assert topics.INSTALL_TOPIC == '/paving/install_result'


def test_install_order_matches_protocol():
    # protocol.install_order(3, 4): 먼 줄 r=0 왼→오, r=1 오→왼, r=2 왼→오
    assert H.install_order(3, 4) == [0, 1, 2, 3, 7, 6, 5, 4, 8, 9, 10, 11]
    assert H.pos_index(1, 3, 4) == 0
    assert H.pos_index(5, 3, 4) == 7
    assert H.pos_index(8, 3, 4) == 4
    assert H.pos_index(9, 3, 4) == 8
    assert H.pos_index(12, 3, 4) == 11


def test_judge_code_mapping():
    assert H.judge_code({'status': 'PASS'}) == (H.J_PASS, None)
    assert H.judge_code({'status': 'STEP_FAIL'}) == (H.J_FAIL, None)
    assert H.judge_code({'status': 'STEP_FAIL', 'accepted': True}) == (H.J_ACCEPT, None)
    assert H.judge_code({'status': 'INSERT_FAIL'}) == (H.J_FAIL, None)
    assert H.judge_code({'status': 'PROBE_TIMEOUT'}) == (H.J_MEAS_FAIL, None)
    assert H.judge_code({'status': 'MISSING'}) == (H.J_NOT_INST, None)
    assert H.judge_code({'status': 'MISSING', 'install_status': 'PLACED'}) == (H.J_FAIL, 'missing_after_place')


def test_parse_request():
    assert H.parse_request('') == (None, None)
    assert H.parse_request('{}') == (None, None)
    assert H.parse_request('{"cells": [9, 10], "tol": 1.0}') == ([9, 10], 1.0)
    assert H.parse_request('{"tol": 99}') == (None, None)   # 범위 밖 → yaml
    assert H.parse_request('not json') == (None, None)


def test_parse_hmi_answer():
    ask = {'id': 3, 'cell': 9, 'actions': ['repress', 'replace', 'accept', 'stop']}
    assert H.parse_hmi_answer('{"id": 3, "cell": 9, "choice": "repress"}', ask) == 'repress'
    assert H.parse_hmi_answer('{"id": 2, "cell": 9, "choice": "repress"}', ask) is None   # 지난 질문
    assert H.parse_hmi_answer('{"id": 3, "cell": 8, "choice": "repress"}', ask) is None
    assert H.parse_hmi_answer('{"id": 3, "choice": "retry"}', ask) is None                # 선택지 밖
    assert H.parse_hmi_answer('{"choice": "accept"}', ask) == 'accept'
    assert H.parse_hmi_answer('{"choice": "accept"}', None) is None


def test_pos_index_matches_layout_row_col():
    cfg = {**CFG, 'layout': {**CFG['layout'], 'numbering': 'ui'}}
    res = run_inspection(FakeRobotIO(WS, lambda x, y: 120.0), cfg)
    for r in res:
        assert H.pos_index(r['cell_id'], 3, 4) == r['row'] * 4 + r['col']


def ui_surface(raised):
    cfg = {**CFG, 'layout': {**CFG['layout'], 'numbering': 'ui'}}
    frame = AreaFrame((400.0, -150.0), (700.0, -150.0))
    where = {}
    for c in build_cells(cfg['layout']):
        for uv in c.points_uv:
            where[tuple(round(v, 3) for v in frame.to_base(*uv))] = c.cell_id
    return cfg, lambda x, y: 123.0 if where[(round(x, 3), round(y, 3))] in raised else 120.0


def test_request_to_result_json_with_ask():
    """가짜 로봇: 요청(칸 9~12, tol 1.5) → 상태 JSON. 칸 9 높음 → ask → accept."""
    cfg, surface = ui_surface({9})
    cfg = {**cfg, 'judge': {**cfg['judge'], 'tolerance': 1.5}}
    st = H.InspectState(3, 4)
    cells, tol = H.parse_request('{"cells": [9, 10, 11, 12], "tol": 1.5}')
    dec = AutoDecider({'STEP_FAIL': 'accept'})
    sent, snaps = [], []
    dec.on_question = lambda q: (sent.append(st.ask(q)), snaps.append(json.loads(st.to_json())))
    dec.on_answer = lambda q, c: st.answered()
    st.start(cells, tol)
    run_inspection(FakeRobotIO(WS, surface), cfg, cells, on_result=st.result, decider=dec,
                   on_cell_start=st.measuring)
    st.done({'PASS': 3}, '/tmp/x.csv')
    d = json.loads(st.to_json())
    assert snaps[0]['state'] == 'deciding' and snaps[0]['current'] == H.pos_index(9, 3, 4)
    a = sent[0]
    assert a['id'] == 1 and a['cell'] == 9 and a['code'] == 'STEP_FAIL' and a['unit'] == 'mm'
    assert a['actions'] == ['repress', 'replace', 'accept', 'stop']
    assert a['limit'] == 1.5 and a['value'] > 1.5 and '9번 칸' in a['msg']
    assert d['state'] == 'done' and d['ask'] is None and d['numbering'] == 'ui' and d['csv'] == '/tmp/x.csv'
    i9 = H.pos_index(9, 3, 4)
    assert d['judge'][i9] == H.J_ACCEPT and d['status'][i9] == 'STEP_FAIL' and 'step' in d['reasons'][i9]
    for c in (10, 11, 12):
        assert d['judge'][H.pos_index(c, 3, 4)] == H.J_PASS
    assert d['dz'][H.pos_index(1, 3, 4)] is None and d['judge'][H.pos_index(1, 3, 4)] == H.J_NONE
    assert d['ref_z'] is not None and d['tol'] == 1.5 and d['cells'] == [9, 10, 11, 12]


def test_missing_after_place_is_fail():
    st = H.InspectState(3, 4)
    st.start([1], 1.5)
    st.result({'cell_id': 1, 'status': 'MISSING', 'install_status': 'PLACED', 'worst_dev_mm': None,
               'ref_z_mm': 0.0})
    d = json.loads(st.to_json())
    assert d['judge'][0] == H.J_FAIL and d['reasons'][0] == 'missing_after_place'
