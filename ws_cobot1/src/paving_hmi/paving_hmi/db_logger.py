"""보도블럭 시공 DB 기록 노드 (SQLite).

HMI·작업 노드와 독립적으로 토픽만 듣고 기록한다 → 실물/가상 어느 쪽이든 그대로 동작.
  구독: /paving/status (작업 상태), /paving/cmd (작업자 명령), /dsr01/joint_states (관절)

테이블
  runs          시공 1회 (시작·종료 시각, 계획, 보정값, 결과 수)
  events        운행 로그 (상태 변경, 단계, 동작, 알람, 작업자 명령, 통신)
  alarms        알람 이력 (발생·해제 시각, 코드, 내용, 작업자 선택)
  robot_samples 로봇 데이터 (관절 6축, 힘, 툴 높이, 상태, 단계) 주기 저장
  block_results 칸별 결과 (설치 상태, 단차, 판정)

파라미터
  db_path     : DB 파일 (기본 ~/ws_cobot_pjt/paving_logs/paving.db)
  sample_hz   : robot_samples 저장 주기 (기본 5 Hz)
"""
import json
import math
import os
import sqlite3
import time
from datetime import datetime

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from paving_hmi import protocol as P

SCHEMA = """
CREATE TABLE IF NOT EXISTS runs (
  id INTEGER PRIMARY KEY AUTOINCREMENT,
  started_at TEXT, ended_at TEXT, result TEXT,
  plan TEXT, calib TEXT, ok INTEGER, fail INTEGER, skip INTEGER, duration_s REAL
);
CREATE TABLE IF NOT EXISTS events (
  id INTEGER PRIMARY KEY AUTOINCREMENT,
  ts TEXT, run_id INTEGER, level TEXT, kind TEXT, message TEXT
);
CREATE TABLE IF NOT EXISTS alarms (
  id INTEGER PRIMARY KEY AUTOINCREMENT,
  run_id INTEGER, raised_at TEXT, cleared_at TEXT, code TEXT, message TEXT, action TEXT, stage TEXT
);
CREATE TABLE IF NOT EXISTS robot_samples (
  id INTEGER PRIMARY KEY AUTOINCREMENT,
  ts TEXT, run_id INTEGER, state TEXT, stage TEXT,
  j1 REAL, j2 REAL, j3 REAL, j4 REAL, j5 REAL, j6 REAL,
  force_n REAL, height_mm REAL
);
CREATE TABLE IF NOT EXISTS block_results (
  run_id INTEGER, cell INTEGER, install_no INTEGER, state TEXT, dz_mm REAL, judge TEXT, updated_at TEXT,
  PRIMARY KEY (run_id, cell)
);
CREATE INDEX IF NOT EXISTS idx_events_run ON events(run_id);
CREATE INDEX IF NOT EXISTS idx_samples_run ON robot_samples(run_id);
"""

CELL_TEXT = {P.CELL_WAIT: "대기", P.CELL_DOING: "작업 중", P.CELL_DONE: "완료", P.CELL_FAIL: "실패", P.CELL_SKIP: "건너뜀"}
JUDGE_TEXT = {**P.JUDGE_TEXT, P.J_NONE: ""}
LINK_TIMEOUT = 1.0


def now():
    return datetime.now().isoformat(timespec="milliseconds")


class DbLogger(Node):
    def __init__(self):
        super().__init__("paving_db_logger")
        default = os.path.expanduser("~/ws_cobot_pjt/paving_logs/paving.db")
        self.db_path = os.path.expanduser(self.declare_parameter("db_path", default).value)
        self.sample_period = 1.0 / float(self.declare_parameter("sample_hz", 5.0).value)
        os.makedirs(os.path.dirname(self.db_path), exist_ok=True)
        self.db = sqlite3.connect(self.db_path)
        self.db.executescript(SCHEMA)
        self.db.commit()

        self.status = None
        self.prev = None
        self.status_time = 0.0
        self.link_ok = False
        self.joints = None
        self.run_id = None
        self.run_t0 = 0.0
        self.alarm_row = None
        self.last_action_cmd = None
        self.blocks = {}

        self.create_subscription(String, P.STATUS_TOPIC, self.on_status, 10)
        self.create_subscription(String, P.CMD_TOPIC, self.on_cmd, 10)
        self.create_subscription(JointState, P.JOINT_TOPIC, self.on_joint, 10)
        self.create_timer(self.sample_period, self.sample)
        self.create_timer(1.0, self.check_link)
        self.create_timer(2.0, self.db.commit)
        self.get_logger().info(f"DB 기록 시작: {self.db_path} (로봇 데이터 {1 / self.sample_period:.0f} Hz)")
        self.event("INFO", "system", "DB 기록 노드 시작")

    # ------------------------------------------------------------------ 기록 도우미
    def event(self, level, kind, msg):
        self.db.execute("INSERT INTO events (ts, run_id, level, kind, message) VALUES (?,?,?,?,?)",
                        (now(), self.run_id, level, kind, msg))

    def start_run(self, s):
        self.db.execute("INSERT INTO runs (started_at, plan, calib) VALUES (?,?,?)",
                        (now(), json.dumps(s.get("plan"), ensure_ascii=False),
                         json.dumps(s.get("calib"), ensure_ascii=False)))
        self.run_id = self.db.execute("SELECT last_insert_rowid()").fetchone()[0]
        self.run_t0 = time.time()
        self.blocks = {}
        self.event("INFO", "run", f"시공 #{self.run_id} 시작")
        self.db.commit()

    def end_run(self, result, s):
        if self.run_id is None:
            return
        self.db.execute("UPDATE runs SET ended_at=?, result=?, ok=?, fail=?, skip=?, duration_s=? WHERE id=?",
                        (now(), result, s.get("ok"), s.get("fail"), s.get("skip"),
                         round(time.time() - self.run_t0, 1), self.run_id))
        self.event("INFO", "run", f"시공 #{self.run_id} 종료: {result} (완료 {s.get('ok')}, 건너뜀 {s.get('skip')})")
        self.db.commit()
        self.run_id = None

    # ------------------------------------------------------------------ 구독
    def on_joint(self, msg):
        if len(msg.position) >= 6:
            self.joints = [round(math.degrees(p), 3) for p in msg.position[:6]]

    def on_cmd(self, msg):
        try:
            c = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        cmd = c.get("cmd")
        if cmd == "action":
            self.last_action_cmd = c.get("name")
            text = f"알람 처리: {P.ACTIONS.get(c.get('name'), c.get('name'))}"
        elif cmd == "plan":
            text = "계획 적용: " + json.dumps({k: v for k, v in c.items() if k != "cmd"}, ensure_ascii=False)
        else:
            text = cmd
        self.event("WARN" if cmd in ("estop", "stop") else "INFO", "command", f"[작업자] {text}")

    def on_status(self, msg):
        try:
            s = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        self.status, self.status_time = s, time.time()
        p = self.prev or {}
        st, pst = s["state"], p.get("state")

        # 시공 1회의 시작과 끝
        if st == P.RUNNING and (pst == P.READY or self.run_id is None):
            self.start_run(s)                           # 기록 노드가 중간에 켜진 경우도 새 시공으로 기록
        if st == P.DONE and pst != P.DONE:
            self.end_run("완료", s)
        if st in (P.IDLE, P.READY) and pst in (P.STOPPED, P.DONE, P.ALARM) and self.run_id is not None:
            self.end_run("중단 (새 계획)", p)

        if st != pst:
            self.event("ERROR" if st == P.ESTOP else "INFO", "state", f"상태: {P.STATE_TEXT.get(st, st)}")
        if s["stage"] != p.get("stage") and s["stage"] >= 0:
            self.event("INFO", "stage", f"단계 시작: {P.STAGES[s['stage']]}")
        if s["action"] and s["action"] != p.get("action"):
            self.event("INFO", "action", s["action"])

        # 알람 발생 / 해제
        alarm, palarm = s.get("alarm"), p.get("alarm")
        if alarm and alarm != palarm:
            if self.alarm_row:
                self.clear_alarm()
            stage = P.STAGES[s["stage"]] if 0 <= s["stage"] < 4 else ""
            cur = self.db.execute(
                "INSERT INTO alarms (run_id, raised_at, code, message, stage) VALUES (?,?,?,?,?)",
                (self.run_id, now(), alarm["code"], alarm["msg"], stage))
            self.alarm_row = cur.lastrowid
            self.last_action_cmd = None
            self.event("ERROR", "alarm", f"[{alarm['code']}] {alarm['msg']}")
            self.db.commit()
        elif not alarm and palarm and self.alarm_row:
            self.clear_alarm()

        self.update_blocks(s)
        self.prev = s

    def clear_alarm(self):
        action = self.last_action_cmd or ("reset" if self.prev and self.prev.get("state") == P.ESTOP else "")
        self.db.execute("UPDATE alarms SET cleared_at=?, action=? WHERE id=?",
                        (now(), {"reset": "비상정지 해제"}.get(action, P.ACTIONS.get(action, action)), self.alarm_row))
        self.alarm_row = None

    def update_blocks(self, s):
        if self.run_id is None or not s.get("plan"):
            return
        order = {idx: n + 1 for n, idx in enumerate(P.plan_order(s["plan"]))}
        cells, dz, judge = s["place"]["cells"], s["inspect"]["dz"], s["inspect"]["judge"]
        for i, c in enumerate(cells):
            key = (c, dz[i], judge[i])
            if c == P.CELL_WAIT and dz[i] is None or self.blocks.get(i) == key:
                continue
            self.blocks[i] = key
            self.db.execute(
                "INSERT INTO block_results (run_id, cell, install_no, state, dz_mm, judge, updated_at) "
                "VALUES (?,?,?,?,?,?,?) ON CONFLICT(run_id, cell) DO UPDATE SET "
                "state=excluded.state, dz_mm=excluded.dz_mm, judge=excluded.judge, updated_at=excluded.updated_at",
                (self.run_id, i, order.get(i), CELL_TEXT.get(c, str(c)), dz[i], JUDGE_TEXT.get(judge[i], ""), now()))

    # ------------------------------------------------------------------ 주기 작업
    def sample(self):
        s = self.status if time.time() - self.status_time < LINK_TIMEOUT else None
        if not s and not self.joints:
            return
        if s and s["state"] in (P.IDLE, P.READY, P.DONE) and self.run_id is None:
            return                                      # 작업이 없을 때는 저장하지 않음
        j = self.joints or [None] * 6
        stage = P.STAGES[s["stage"]] if s and 0 <= s["stage"] < 4 else ""
        self.db.execute(
            "INSERT INTO robot_samples (ts, run_id, state, stage, j1, j2, j3, j4, j5, j6, force_n, height_mm) "
            "VALUES (?,?,?,?,?,?,?,?,?,?,?,?)",
            (now(), self.run_id, s["state"] if s else "", stage, *j,
             s["force"] if s else None, s["height"] if s else None))

    def check_link(self):
        ok = time.time() - self.status_time < LINK_TIMEOUT
        if ok != self.link_ok:
            self.event("INFO" if ok else "ERROR", "link", "작업 노드 연결됨" if ok else "작업 노드 연결 끊김")
            self.link_ok = ok

    def close(self):
        self.event("INFO", "system", "DB 기록 노드 종료")
        self.db.commit()
        self.db.close()


def main(args=None):
    rclpy.init(args=args)
    node = DbLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
