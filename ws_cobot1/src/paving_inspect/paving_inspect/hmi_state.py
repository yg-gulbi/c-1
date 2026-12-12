"""HMI 로 보내는 검사 상태 (/paving/inspect_result). ROS 없음.

모양은 HMI 재고 노드(/paving/stock_count)와 같은 규칙: 상태 전체를 한 JSON 으로, 바뀔 때마다 + 1초마다 다시 보냄.
  {"state": "idle|measuring|deciding|done", "current": 위치 인덱스 또는 -1, "rows", "cols", "numbering": "ui",
   "dz": [위치 인덱스 순서, 칸별 평균 대비 최대 편차 mm 또는 null],
   "judge": [protocol J_*: 0 없음 1 합격 2 불합격 3 통과(작업자) 4 측정 실패 5 미설치],
   "status": [PASS|STEP_FAIL|MISSING|PROBE_TIMEOUT|INSERT_FAIL 또는 null], "reasons": [...], "tilt": [...],
   "ref_z", "tol", "ask": null 또는 {"id", "cell": 설치번호, "code", "msg", "actions", "value", "limit", "unit"},
   "summary", "csv", "seq", "msg"}
위치 인덱스 = r*cols + c (r=0 로봇에서 가장 먼 줄). protocol.install_order 와 같은 규칙으로
설치번호 k+1 은 install_order[k] 위치 (paving_inspect layout numbering: ui 와 같은 번호).
"""
import json

J_NONE, J_PASS, J_FAIL, J_ACCEPT, J_MEAS_FAIL, J_NOT_INST = 0, 1, 2, 3, 4, 5


def install_order(rows, cols):
    """paving_hmi protocol.install_order (인도 하나) 와 같은 규칙."""
    order = []
    for r in range(rows):
        cs = range(cols) if r % 2 == 0 else range(cols - 1, -1, -1)
        order += [r * cols + c for c in cs]
    return order


def pos_index(cell_no, rows, cols):
    """설치번호(1부터) → HMI 위치 인덱스."""
    return install_order(rows, cols)[int(cell_no) - 1]


def judge_code(res):
    """칸 결과 dict → (J_* 숫자, 추가 사유 또는 None)."""
    st = res.get('status')
    if st == 'PASS':
        return J_PASS, None
    if st in ('STEP_FAIL', 'INSERT_FAIL'):
        return (J_ACCEPT if res.get('accepted') else J_FAIL), None
    if st == 'PROBE_TIMEOUT':
        return J_MEAS_FAIL, None
    if st == 'MISSING':
        if res.get('install_status') == 'PLACED':          # 설치했다는데 없음 → 불합격으로 알림
            return J_FAIL, 'missing_after_place'
        return J_NOT_INST, None
    return J_NONE, None


def parse_request(data):
    """/paving/inspect_request → (cells 또는 None, tol 또는 None). 빈 문자열이면 전체·yaml."""
    try:
        d = json.loads(data) if isinstance(data, str) and data.strip() else (data if isinstance(data, dict) else {})
    except ValueError:
        d = {}
    if not isinstance(d, dict):
        d = {}
    cells = d.get('cells')
    try:
        cells = [int(c) for c in cells] if cells else None
    except (TypeError, ValueError):
        cells = None
    tol = d.get('tol')
    try:
        tol = float(tol) if tol is not None else None
        if tol is not None and not (0 < tol <= 5):
            tol = None
    except (TypeError, ValueError):
        tol = None
    return cells, tol


def parse_hmi_answer(data, ask):
    """/paving/inspect_decision → choice (지금 묻는 ask 와 id·cell 이 맞고 actions 안에 있을 때), 아니면 None."""
    if not ask:
        return None
    try:
        d = json.loads(data) if isinstance(data, str) else data
    except ValueError:
        return None
    if not isinstance(d, dict):
        return None
    try:
        if 'id' in d and int(d['id']) != int(ask['id']):
            return None
        if 'cell' in d and d['cell'] is not None and int(d['cell']) != int(ask['cell']):
            return None
    except (TypeError, ValueError):
        return None
    c = d.get('choice')
    return c if c in ask['actions'] else None


ASK_MSG = {
    'STEP_FAIL': '{cell}번 칸 단차 {value:+.2f} mm (허용 ±{limit:.1f} mm{why})',
    'PROBE_TIMEOUT': '{cell}번 칸 측정점 {point}: 측정 실패',
}
REASON_TEXT = {'step': '평균 편차', 'tilt': '기울기', 'neighbor': '이웃 칸 차이'}


class InspectState:
    def __init__(self, rows, cols):
        self.rows, self.cols = rows, cols
        n = rows * cols
        self.s = {'state': 'idle', 'current': -1, 'rows': rows, 'cols': cols, 'numbering': 'ui',
                  'dz': [None] * n, 'judge': [J_NONE] * n, 'status': [None] * n, 'reasons': [None] * n,
                  'tilt': [None] * n, 'ref_z': None, 'tol': None, 'ask': None, 'summary': None, 'csv': None,
                  'cells': [], 'seq': 0, 'msg': '요청 대기'}
        self._ask_id = 0

    def idx(self, cell_no):
        return pos_index(cell_no, self.rows, self.cols)

    def start(self, cells, tol):
        n = self.rows * self.cols
        self.s.update(state='measuring', current=-1, dz=[None] * n, judge=[J_NONE] * n, status=[None] * n,
                      reasons=[None] * n, tilt=[None] * n, ref_z=None, tol=tol, ask=None, summary=None,
                      csv=None, cells=list(cells), seq=self.s['seq'] + 1, msg='측정 중')

    def measuring(self, cell_no):
        self.s['current'] = self.idx(cell_no)
        self.s['msg'] = f'{cell_no}번 칸 측정 중'

    def result(self, res):
        i = self.idx(res['cell_id'])
        code, extra = judge_code(res)
        reason = res.get('fail_reason')
        if extra:
            reason = extra if not reason else f'{reason}+{extra}'
        self.s['dz'][i] = res.get('worst_dev_mm')
        self.s['judge'][i] = code
        self.s['status'][i] = res.get('status')
        self.s['reasons'][i] = reason or res.get('note')
        self.s['tilt'][i] = res.get('tilt_mm')
        self.s['ref_z'] = res.get('ref_z_mm')
        self.s['current'] = -1 if self.s['ask'] is None else self.s['current']

    def ask(self, q):
        """decision.make_question 결과 → ask dict 를 만들어 상태에 넣고 돌려준다."""
        self._ask_id += 1
        alarm, cell = q['alarm'], q['cell_id']
        actions = list(q['options'])
        value, limit = q.get('value'), q.get('limit')
        why = ''
        if q.get('reason'):
            why = ', ' + '·'.join(REASON_TEXT.get(r, r) for r in str(q['reason']).split('+'))
        if alarm == 'STEP_FAIL' and value is not None and limit is not None:
            msg = ASK_MSG['STEP_FAIL'].format(cell=cell, value=value, limit=limit, why=why)
        elif alarm == 'PROBE_TIMEOUT':
            msg = ASK_MSG['PROBE_TIMEOUT'].format(cell=cell, point=q.get('point'))
        else:
            msg = f'{cell}번 칸 {alarm}'
        a = {'id': self._ask_id, 'cell': cell, 'code': alarm, 'msg': msg, 'actions': actions,
             'value': value, 'limit': limit, 'unit': 'mm' if alarm == 'STEP_FAIL' else None}
        self.s.update(ask=a, state='deciding', current=self.idx(cell), msg=msg)
        return a

    def answered(self):
        self.s.update(ask=None, state='measuring', msg='진행 중')

    def done(self, summary, csv_path):
        self.s.update(state='done', current=-1, ask=None, summary=summary, csv=csv_path, msg='검사 끝')

    def to_json(self):
        return json.dumps(self.s, ensure_ascii=False)
