"""HMI ↔ 작업 노드 사이의 약속 (토픽 이름, 상태 코드, 메시지 형식).

두 노드는 std_msgs/String 에 JSON 을 담아 주고받는다 (커스텀 msg 빌드 없이 바로 사용).
HMI 는 화면만 담당하고, 실제 로봇 노드든 가상 검증 노드(task_sim)든 이 약속만 지키면 된다.

/paving/cmd  (HMI → 작업)
  {"cmd": "plan", "area": "upper"|"lower"|"both", "rows": 3, "cols": 4, "pattern": "grid",
   "passes": 3, "flat_force": 20.0, "tol": 1.0}        시공 계획
  {"cmd": "calibrate"}                                   기준 높이 측정 (바닥 Z, 블록 두께)
  {"cmd": "start" | "pause" | "resume" | "stop" | "estop" | "reset"}
  {"cmd": "action", "name": "<ACTIONS 의 키>"}           알람에 대한 선택
  {"cmd": "control", "command": "home"|"gripper_open"|"gripper_close"|"set_speed", "value": %}  수동·속도
  {"cmd": "heartbeat"}                                   HMI 연결 신호 (1초마다, 끊기면 작업 노드 일시정지 E14)
  {"cmd": "robot_error", "msg": "..."}                    두산 오류 level 3 (E08, /dsr01/error)
  {"cmd": "robot_disconnected"}                          두산 연결 끊김 (E09, /dsr01/robot_disconnection)
  {"cmd": "guard_stop", "msg": "..."}                    UI 안전 감시가 로봇을 멈춤 → 작업 노드는 알람 GUARD_STOP
  {"cmd": "robot_fault", "msg": "..."}                   두산 안전 정지 감지 → 작업 노드는 알람 ROBOT_FAULT

/paving/status (작업 → HMI, 10 Hz)
  {
    "state": STATE, "stage": 0~3 또는 -1, "stage_st": [S_*] x4, "action": "현재 동작 설명",
    "calib": {"floor_z": mm, "block_t": mm} 또는 null,
    "plan": {"rows", "cols", "pattern", "passes", "flat_force", "tol"} 또는 null,
    "stock": {"rows", "cols", "heights": [mm|null], "counts": [int|null], "current": i, "need": n},
    "flat": {"pass_done", "passes", "progress": 0~1, "tool": "보관"|"집는 중"|"집음"|"반납 중"},
    "place": {"cells": [CELL_*], "current": i, "phase": "집기"...},
    "inspect": {"dz": [mm|null], "judge": [J_*], "current": i},
    "force": N, "force_limit": N(정지선), "force_warn": N(경고선), "height": mm(바닥 기준 툴 높이),
    "alarm": {"id", "code", "msg", "actions": ["retry", ...], "cell": 설치번호|null,
              "value", "limit", "unit"} 또는 null,
    "ok", "fail", "skip", "robot_state",
    "speed_pct": 1~100, "gripper_closed": bool, "plan_result": {"accepted", "msg", "need"} 또는 null,
    "resume": {"stage", "cell"} 또는 null (정지 후 이어서 할 곳),
    "config_error": 문구 또는 null (E13: 설정 파일 오류면 계획·보정·시작을 받지 않음)
  stock 에는 "measured": [bool], "failed": [bool], "measuring": bool 도 있다 (측정 실패 슬롯은 0개로 세지 않음)
  }
"""

CMD_TOPIC = "/paving/cmd"
STATUS_TOPIC = "/paving/status"
JOINT_TOPIC = "/dsr01/joint_states"
STOCK_REQ_TOPIC = "/paving/stock_request"   # 관제 → 재고 측정 노드(paving_stock): {"need": N}
STOCK_TOPIC = "/paving/stock_count"         # 재고 측정 노드 → 관제: 기둥별 개수·높이·실패 (transient_local, 1초마다)
STOCK_LINK_TIMEOUT = 3.0                    # 이 시간 동안 소식이 없으면 재고 측정 노드 없음

# 힘 경고선 = 정지선 x 이 비율 (넘으면 경고만, 멈추지 않음). 실물에서 조정
FORCE_WARN_RATIO = 0.7

# 작업 상태
IDLE, READY, CALIB, RUNNING, PAUSED, ALARM, STOPPED, DONE, ESTOP = (
    "IDLE", "READY", "CALIB", "RUNNING", "PAUSED", "ALARM", "STOPPED", "DONE", "ESTOP")

STATE_TEXT = {
    IDLE: "대기 (계획·보정 필요)", READY: "준비 완료", CALIB: "기준 측정 중", RUNNING: "자동 시공 중",
    PAUSED: "일시정지", ALARM: "알람", STOPPED: "정지됨", DONE: "시공 완료", ESTOP: "비상정지",
}

# 공정 단계
STAGES = ["적재대 확인", "바닥 평탄화", "블록 설치", "단차 검사"]
S_WAIT, S_DOING, S_DONE, S_ALARM = 0, 1, 2, 3

# 설치 칸 상태
CELL_WAIT, CELL_DOING, CELL_DONE, CELL_FAIL, CELL_SKIP = 0, 1, 2, 3, 4

# 단차 판정
J_NONE, J_PASS, J_FAIL, J_ACCEPT = 0, 1, 2, 3

PLACE_PHASES = ["집기", "이동", "내려놓기", "누르기"]

PATTERNS = {"grid": "일자 (격자)", "running": "지그재그 (엇갈림)"}

# 설치 구역 (인도 두 곳). 팀 문서 ApplyPlan.area: UPPER=1, LOWER=2, BOTH=3
AREAS = {"upper": "위쪽 인도", "lower": "아래쪽 인도", "both": "양쪽 인도"}
MAX_ROWS, MAX_COLS, MAX_CELLS = 4, 7, 28       # 인도 한 곳 최대 4줄 x 7칸, 전체 최대 28칸

# 단차 판정 추가 상태 (팀 문서 Cell.inspect_state)
J_MEAS_FAIL, J_NOT_INST = 4, 5                 # 측정 실패 / 미설치 (실패·건너뜀으로 빈 칸)
JUDGE_TEXT = {J_NONE: "-", J_PASS: "합격", J_FAIL: "불합격", J_ACCEPT: "통과(작업자)",
              J_MEAS_FAIL: "측정 실패", J_NOT_INST: "미설치"}

# 알람 선택지 (키 → 버튼 글자)
ACTIONS = {
    "retry": "재시도", "skip": "건너뛰기", "stop": "정지",
    "remeasure": "보충 후 재측정", "repress": "다시 눌러 넣기",
    "replace": "재설치", "accept": "그대로 통과",
    "redo": "재측정", "use": "그대로 사용",
}

# 알람 코드 → 팀 예외 목록 번호 (01. 예외·오류 상황 리스트). 확인된 것만 적음
ALARM_E = {                              # 노션 「01. 예외·오류 상황 리스트」 E01–E15
    "PROBE_TIMEOUT": "E01", "NO_STOCK": "E02", "GRIP_FAIL": "E03", "FORCE_OVER": "E04",
    "INSERT_FAIL": "E05", "STEP_FAIL": "E06", "E-STOP": "E07",
    "ROBOT_FAULT": "E08", "ROBOT_ERROR": "E08", "ROBOT_LINK": "E09",
    "TARGET_INVALID": "E10", "PLAN_INVALID": "E11", "CALIB_INVALID": "E12", "CONFIG_INVALID": "E13",
    "HMI_LINK": "E14",
}

# 운전 상태별 안내 문구 (01. HMI 화면 구성 · SR-U07)
STATE_HINT = {
    IDLE: "시공 계획을 입력하고 [계획 적용]을 누르세요",
    READY: "[시작]을 누르면 적재대 확인부터 시작합니다",
    RUNNING: "",
    PAUSED: "[재개]로 이어서 하거나 [정지]하세요",
    ALARM: "알람 패널에서 처리 방법을 고르세요",
    STOPPED: "[시작]을 누르면 끝난 단계·칸을 건너뛰고 이어서 합니다",
    ESTOP: "주변을 확인하고 TP 비상정지를 푼 뒤 [비상정지 해제]를 누르세요",
    DONE: "결과를 확인하세요. 새 작업은 [계획 적용]부터 시작합니다",
    CALIB: "기준 높이를 재는 중입니다",
}

# 수동 조작 (Control: HOME, GRIPPER_OPEN, GRIPPER_CLOSE, SET_SPEED)
MANUAL_STATES = (IDLE, READY, STOPPED, DONE)
HEARTBEAT_SEC = 1.0          # HMI → 작업 노드 연결 신호 주기
HEARTBEAT_TIMEOUT = 3.0      # 이 시간 동안 신호가 없으면 작업 노드가 일시정지 (E14)


def plan_areas(plan):
    """계획의 인도 목록. 설치는 로봇에서 먼 위쪽 인도부터."""
    a = (plan or {}).get("area", "upper")
    return ["upper", "lower"] if a == "both" else [a]


def plan_cells(plan):
    return plan["rows"] * plan["cols"] * len(plan_areas(plan)) if plan else 0


def check_plan(plan):
    """계획이 맞는지 확인 (SR-F01). 문제가 없으면 None, 있으면 이유 문구 (E11 PLAN_INVALID)."""
    try:
        r, c = int(plan["rows"]), int(plan["cols"])
        f, t, n = float(plan["flat_force"]), float(plan["tol"]), int(plan["passes"])
    except (KeyError, TypeError, ValueError):
        return "계획 값이 비었거나 숫자가 아닙니다"
    if plan.get("area") not in AREAS:
        return "설치 구역이 올바르지 않습니다"
    if plan.get("pattern") not in PATTERNS:
        return "문양이 올바르지 않습니다"
    if not (1 <= r <= MAX_ROWS and 1 <= c <= MAX_COLS):
        return f"줄·칸이 맵 밖입니다 (인도 한 곳 최대 {MAX_ROWS}줄 x {MAX_COLS}칸)"
    if plan_cells(plan) > MAX_CELLS:
        return f"전체 칸 수가 {MAX_CELLS}칸을 넘습니다"
    if not (1 <= n <= 9) or not (0 < f <= 60) or not (0 < t <= 5) or f != f or t != t:
        return "평탄화 횟수·힘 또는 단차 허용값이 범위를 벗어났습니다"
    return None


def install_order(rows, cols, n_areas=1):
    """설치 순서: 위쪽 인도부터. 인도마다 로봇에서 가장 먼 줄(r=0)부터 가까운 줄로, 한 줄 안에서는 지그재그.
    가까운 줄을 먼저 깔면 먼 줄을 깔 때 팔이 이미 깐 블록 위를 지나가므로 먼 줄부터 깐다.
    칸 번호(인덱스)는 인도 a, 줄 r, 칸 c → a*rows*cols + r*cols + c."""
    order = []
    for a in range(n_areas):
        base = a * rows * cols
        for r in range(rows):
            cs = range(cols) if r % 2 == 0 else range(cols - 1, -1, -1)
            order += [base + r * cols + c for c in cs]
    return order


def plan_order(plan):
    return install_order(plan["rows"], plan["cols"], len(plan_areas(plan))) if plan else []
