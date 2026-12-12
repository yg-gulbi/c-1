"""검사 중 작업자 선택 (SR-F12, F13 후속 처리). ROS에 의존하지 않는 부분.

HMI 연동 (12-12): 질문은 /paving/inspect_result 의 "ask", 답은 /paving/inspect_decision (hmi_state.py, topics.py).
아래 예전 형식도 당분간 같이 쓴다.
질문 (inspect_node 가 /paving/inspect/result 에 발행):
  {"type": "need_decision", "alarm": "STEP_FAIL", "cell_id": 3, "options": ["repress", "replace", "accept", "stop"]}
  {"type": "need_decision", "alarm": "PROBE_TIMEOUT", "cell_id": 3, "point": 0, "options": ["retry", "skip", "stop"]}
답 (/paving/cmd, deprecated → /paving/inspect_decision):
  {"cmd": "inspect_decision", "cell_id": 3, "alarm": "STEP_FAIL", "choice": "repress"}
선택지 이름은 HMI(paving_hmi task_sim STEP_FAIL 알람)와 같다: repress / replace / accept.
설치 결과 (/paving/install_result, 예전 /paving/install/result 도 받음):
  {"cell_id": 3, "status": "PLACED" | "FAILED" | "SKIPPED"}

TopicDecider(토픽으로 답을 기다림)는 rclpy가 필요해서 inspect_node.py 에 있다.
"""
import json

STEP_FAIL, PROBE_TIMEOUT = 'STEP_FAIL', 'PROBE_TIMEOUT'
OPTIONS = {
    STEP_FAIL: ['repress', 'replace', 'accept', 'stop'],
    PROBE_TIMEOUT: ['retry', 'skip', 'stop'],
}
OPTION_TEXT = {
    'repress': '톡톡 두드려 넣기 후 다시 측정 (튀어나온 블록만)',
    'replace': '빼고 다시 설치 요청 (설치 쪽에서 처리, 상태 유지)',
    'accept': '작업자 판단으로 승인 (STEP_FAIL 유지, accepted)',
    'stop': '검사 중단',
    'retry': '같은 점 다시 측정',
    'skip': '이 점 건너뛰기 (측정 실패로 둠)',
}
INSTALL_STATUSES = ('PLACED', 'FAILED', 'SKIPPED')
INSTALL_NOT_PLACED = ('FAILED', 'SKIPPED')


def make_question(alarm, cell_id, point=None):
    q = {'type': 'need_decision', 'alarm': alarm, 'cell_id': cell_id}
    if alarm == PROBE_TIMEOUT:
        q['point'] = point
    q['options'] = list(OPTIONS[alarm])
    return q


def safe_choice(choice, alarm, fallback='stop'):
    """선택지에 없는 값이면 fallback(그것도 없으면 'stop')."""
    opts = OPTIONS[alarm]
    if choice in opts:
        return choice
    return fallback if fallback in opts else 'stop'


def parse_answer(data, cell_id, alarm):
    """/paving/cmd 메시지(str 또는 dict) → 이 질문에 맞는 답이면 choice, 아니면 None."""
    try:
        d = json.loads(data) if isinstance(data, str) else data
    except ValueError:
        return None
    if not isinstance(d, dict) or d.get('cmd') != 'inspect_decision':
        return None
    try:
        if int(d.get('cell_id')) != int(cell_id) or d.get('alarm') != alarm:
            return None
    except (TypeError, ValueError):
        return None
    return d.get('choice') if d.get('choice') in OPTIONS[alarm] else None


def parse_install_result(data):
    """/paving/install/result 메시지 → (cell_id, status), 형식이 틀리면 None."""
    try:
        d = json.loads(data) if isinstance(data, str) else data
        cid, st = int(d['cell_id']), d['status']
    except (ValueError, TypeError, KeyError):
        return None
    return (cid, st) if st in INSTALL_STATUSES else None


class Decider:
    """ask(alarm, cell_id, options, point=None) → choice. on_question(dict)이 있으면 묻기 전에 부른다."""
    on_question = None
    on_answer = None          # on_answer(question, choice): 답이 정해진 뒤 (HMI ask 지우기용)

    def ask(self, alarm, cell_id, options, point=None):
        raise NotImplementedError

    def decide(self, alarm, cell_id, point=None, info=None):
        """info: 질문에 덧붙일 값 (STEP_FAIL: value 편차, limit 허용, reason 사유). HMI ask 로 나간다."""
        q = make_question(alarm, cell_id, point)
        if info:
            q.update({k: v for k, v in info.items() if k not in q})
        if self.on_question:
            self.on_question(q)
        choice = safe_choice(self.ask(alarm, cell_id, q['options'], point), alarm)
        if self.on_answer:
            self.on_answer(q, choice)
        return choice


class AutoDecider(Decider):
    """정해 둔 선택을 돌려준다 (시험·무인 실행). choices: {alarm: choice}. asked 에 질문 기록."""

    def __init__(self, choices, default='stop'):
        self.choices = {k: (list(v) if isinstance(v, list) else v) for k, v in choices.items()}
        self.default, self.asked = default, []

    def ask(self, alarm, cell_id, options, point=None):
        self.asked.append((alarm, cell_id, point))
        c = self.choices.get(alarm, self.default)
        if isinstance(c, list):  # 순서대로 쓰고 마지막 값을 계속 씀 (시험용)
            c = c.pop(0) if len(c) > 1 else c[0]
        return c


class TerminalDecider(Decider):
    """터미널에 선택지를 보이고 번호(또는 이름)를 받는다. 입력이 끊기면(EOF) on_timeout."""

    def __init__(self, on_timeout='stop', input_fn=input, print_fn=print):
        self.on_timeout, self.input, self.print = on_timeout, input_fn, print_fn

    def ask(self, alarm, cell_id, options, point=None):
        where = f'칸 {cell_id}' + (f' 측정점 {point}' if point is not None else '')
        self.print(f'[작업자 선택] {where}: {alarm}')
        for i, o in enumerate(options, 1):
            self.print(f'  {i}) {o} - {OPTION_TEXT.get(o, "")}')
        while True:
            try:
                s = self.input(f'번호 1~{len(options)}: ').strip().lower()
            except EOFError:
                self.print(f'입력 없음 → {self.on_timeout}')
                return safe_choice(self.on_timeout, alarm)
            if s.isdigit() and 1 <= int(s) <= len(options):
                return options[int(s) - 1]
            if s in options:
                return s
            self.print('잘못된 입력입니다. 다시 고르세요.')


def make_decider(dcfg, source=None):
    """decision 설정 → terminal / auto Decider. topic 은 inspect_node 에서 만든다 (None 반환)."""
    src = source or dcfg.get('source', 'terminal')
    if src == 'auto':
        return AutoDecider(dcfg.get('auto_choices', {STEP_FAIL: 'accept', PROBE_TIMEOUT: 'skip'}))
    if src == 'terminal':
        return TerminalDecider(dcfg.get('on_timeout', 'stop'))
    if src in ('topic', 'hmi'):
        return None
    raise ValueError(f'decision.source 는 hmi | terminal | topic | auto 중 하나여야 합니다: {src}')
