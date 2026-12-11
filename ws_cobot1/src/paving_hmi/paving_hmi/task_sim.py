"""보도블럭 시공 가상 검증 노드 (로봇 없이 HMI 검증용).

/paving/cmd 를 받아 공정을 흉내 내고 /paving/status 를 10 Hz 로 발행한다.
실제 로봇 작업 노드도 같은 토픽/형식(protocol.py)만 지키면 HMI 는 그대로 쓸 수 있다.
팀 문서(00. SR별 담당 및 시험 계획표, 01. HMI 화면 구성, 01. 인터페이스 정의서)의 동작을 흉내 낸다.

공정 (전부 자동, 비전 없음 → 모든 판단은 힘으로 눌러 잰 높이)
  보정    : 바닥 기준 Z, 블록 두께 측정 (실패하면 저장 안 함, 이전 값과 차이가 크면 확인 E12)
  ① 적재대 확인 : 기둥마다 눌러서 높이 측정 → 높이 / 두께 = 쌓인 개수 (측정 실패는 0개로 세지 않음)
  ② 바닥 평탄화 : 평탄화 판 집기 → 일정 힘으로 누르며 N회 → 판 반납
  ③ 블록 설치   : 적재대에서 집기 → 이동 → 내려놓기 → 누르기 (설치 순서 번호 = 칸 번호)
                  집는 순서는 기둥 1 → 2 → 3 → 4 → 1 ... 한 장씩 (모든 기둥이 한 층씩 같이 내려감)
  ④ 단차 검사   : 설치한 블록 윗면을 눌러 높이 측정 → 합격 / 불합격 / 측정 실패 / 미설치

일부러 섞는 실패 (fail_rate 로 빈도 조절)
  PROBE_TIMEOUT, NO_STOCK, GRIP_FAIL, FORCE_OVER, INSERT_FAIL, STEP_FAIL, CALIB_INVALID, TARGET_INVALID

파라미터
  speed       : 진행 속도 배율 (기본 1.0). HMI 속도 슬라이더(%)가 여기에 곱해진다
  fail_rate   : 실패 확률 배율 (기본 1.0, 0 이면 실패 없음)
  stock_rows / stock_cols : 적재대 기둥 배치, 세로 x 가로 (기본 4 x 1)
  stock_start : 처음 적재대에 있는 블록 수 (기본 12, 부족 알람 시험은 10)
  max_stack   : 한 기둥에 쌓을 수 있는 최대 개수 (기본 3)
  heartbeat   : HMI 연결 신호 감시 (기본 true, 끊기면 일시정지 E14)
  config_error: 설정 파일 오류 흉내 (E13). 문구를 주면 IDLE 에 머물고 계획·보정·시작을 거부
"""
import json
import math
import random
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from paving_hmi import protocol as P

PROBE_START_H = 60.0      # 측정 시작 높이 (바닥 기준, mm)
PLACE_LIMIT_N = 30.0      # 블록 누르기 반력 한계
PROBE_LIMIT_N = 15.0      # 높이 측정 접촉 힘
PROBE_TIMEOUT_S = 3.0     # 접촉 제한 시간
CALIB_DIFF_MM = 0.5       # 이전 보정값과 이만큼 넘게 다르면 확인 (E12)
WORK_X_MM = (200.0, 700.0)   # 가상 작업 영역 (E10 목표 좌표 검사 흉내)


class PavingTaskSim(Node):
    def __init__(self):
        super().__init__("paving_task_sim")
        dp = self.declare_parameter
        self.speed = float(dp("speed", 1.0).value)
        self.fail_rate = float(dp("fail_rate", 1.0).value)
        self.stock_rows = int(dp("stock_rows", 4).value)
        self.stock_cols = int(dp("stock_cols", 1).value)
        self.max_stack = int(dp("max_stack", 3).value)
        self.use_heartbeat = bool(dp("heartbeat", True).value)
        self.config_error = str(dp("config_error", "").value) or None
        self.stock_true = self.fill_stock(int(dp("stock_start", 12).value))

        self.pub = self.create_publisher(String, P.STATUS_TOPIC, 10)
        self.create_subscription(String, P.CMD_TOPIC, self.on_cmd, 10)

        self.dt = 0.1
        self.calib = None
        self.plan = None
        self.plan_result = None
        self.state = P.IDLE
        self.job = None
        self.manual = None          # 수동 동작 (홈 복귀 등)
        self.pending = None
        self.ext_alarm = None       # UI 안전 감시가 보낸 정지 (GUARD_STOP / ROBOT_FAULT)
        self.alarm_id = 0
        self.alarm_prev = None      # 알람 전 상태 (RUNNING / CALIB)
        self.speed_pct = 100.0
        self.gripper_closed = False
        self.last_hb = None
        self.reset_progress()
        self.create_timer(self.dt, self.tick)
        self.get_logger().info("보도블럭 가상 검증 노드 시작 (speed=%.1f, fail_rate=%.1f, 적재대 %dx%d, 블록 %d개)"
                               % (self.speed, self.fail_rate, self.stock_rows, self.stock_cols,
                                  sum(self.stock_true)))

    # ------------------------------------------------------------------ 상태
    def fill_stock(self, n, base=None):
        s = list(base) if base else [0] * (self.stock_rows * self.stock_cols)
        for _ in range(n):
            free = [i for i, c in enumerate(s) if c < self.max_stack]
            if not free:
                break
            s[random.choice(free)] += 1
        return s

    def reset_progress(self):
        n = P.plan_cells(self.plan)
        ns = self.stock_rows * self.stock_cols
        self.stage = -1
        self.stage_st = [P.S_WAIT] * 4
        self.action = ""
        self.heights = [None] * ns
        self.counts = [None] * ns
        self.slot_fail = [False] * ns
        self.stock_cur = -1
        self.pick_next = 0          # 다음에 집을 기둥: 1 → 2 → 3 → 4 → 1 ... 한 장씩 (층별로 같이 내려감)
        self.pass_done = 0
        self.flat_prog = 0.0
        self.tool = "보관"
        self.cells = [P.CELL_WAIT] * n
        self.place_cur = -1
        self.phase = ""
        self.dz = [None] * n
        self.judge = [P.J_NONE] * n
        self.insp_cur = -1
        self.force = 0.0
        self.force_limit = PROBE_LIMIT_N
        self.height = PROBE_START_H
        self.alarm = None
        self.ok = self.fail = self.skip = 0

    def chance(self, p):
        return random.random() < p * self.fail_rate

    def cell_no(self, idx):
        """칸 인덱스 → 설치 순서 번호 (1부터, 팀 문서의 칸 번호)."""
        return P.plan_order(self.plan).index(idx) + 1

    # ------------------------------------------------------------------ 명령
    def on_cmd(self, msg):
        try:
            c = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().error(f"잘못된 명령: {msg.data}")
            return
        cmd = c.get("cmd")
        if cmd == "heartbeat":
            self.last_hb = time.time()
            return
        self.get_logger().info(f"명령 수신: {cmd} {c.get('name', c.get('command', ''))}")
        idle_like = (P.IDLE, P.READY, P.STOPPED, P.DONE)

        if cmd == "estop":
            self.manual = None
            self.abort(P.ESTOP)
            self.alarm_id += 1
            self.alarm = {"id": self.alarm_id, "code": "E-STOP", "actions": [],
                          "msg": "비상정지 버튼이 눌렸습니다. 주변을 확인하고 TP 비상정지를 푼 뒤 [비상정지 해제]"}
        elif cmd in ("guard_stop", "robot_fault", "robot_error", "robot_disconnected"):
            if self.state in (P.RUNNING, P.CALIB) and self.job:
                self.ext_alarm = {
                    "guard_stop": ("GUARD_STOP", f"사전 정지: {c.get('msg', '')}. 원인 확인 후 [재시도]"),
                    "robot_fault": ("ROBOT_FAULT", f"두산 안전 정지: {c.get('msg', '')}. 해제 후 [재시도]"),
                    "robot_error": ("ROBOT_ERROR", f"두산 오류: {c.get('msg', '')}. TP 확인 후 [재시도]"),
                    "robot_disconnected": ("ROBOT_LINK", "로봇 연결 끊김: 케이블 확인, bringup 재실행 후 [재시도]"),
                }[cmd]
        elif self.state == P.ESTOP:
            if cmd == "reset":
                self.alarm = None
                self.state = P.STOPPED if self.plan and self.calib else P.IDLE
        elif cmd == "control":
            self.control(c.get("command"), c.get("value"))
        elif self.config_error and cmd in ("plan", "calibrate", "start"):
            msg = f"[E13 CONFIG_INVALID] {self.config_error} → 파일을 고친 뒤 작업 노드를 다시 실행하세요"
            self.plan_result = {"accepted": False, "msg": msg, "need": 0}
            self.get_logger().error(msg)
        elif cmd == "plan" and self.state in (P.IDLE, P.READY, P.DONE, P.STOPPED):
            plan = {k: c.get(k) for k in ("area", "rows", "cols", "pattern", "passes", "flat_force", "tol")}
            plan["area"] = plan["area"] or "upper"
            why = P.check_plan(plan)
            if why:                                     # E11: 계획을 받지 않고 이동 명령도 없음
                self.plan_result = {"accepted": False, "msg": f"[E11 PLAN_INVALID] {why}", "need": 0}
                self.get_logger().warning(self.plan_result["msg"])
                return
            self.plan = plan
            self.reset_progress()
            self.plan_result = {"accepted": True, "need": P.plan_cells(plan),
                                "msg": f"계획 적용: 필요 블록 {P.plan_cells(plan)}개"}
            self.state = P.READY if self.calib else P.IDLE
        elif cmd == "calibrate" and self.state in idle_like:
            self.state = P.CALIB
            self.job = self.calib_job()
        elif cmd == "start" and self.state in (P.READY, P.STOPPED) and self.plan and self.calib:
            self.state = P.RUNNING
            self.job = self.main_job()
            self.last_hb = time.time()
        elif cmd == "pause" and self.state == P.RUNNING:
            self.state = P.PAUSED
            self.force = 0.0
        elif cmd == "resume" and self.state == P.PAUSED:
            self.state = P.RUNNING
            self.last_hb = time.time()
        elif cmd == "stop" and self.state in (P.RUNNING, P.PAUSED, P.ALARM, P.CALIB):
            self.abort(P.STOPPED)
        elif cmd == "action" and self.state == P.ALARM and self.alarm:
            name = c.get("name")
            if name not in self.alarm["actions"]:
                return
            if name == "stop":
                self.abort(P.STOPPED)
            else:
                self.pending = name
                self.state = self.alarm_prev or P.RUNNING

    def control(self, command, value):
        if command == "set_speed":
            try:
                self.speed_pct = min(100.0, max(1.0, float(value)))
            except (TypeError, ValueError):
                return
            return
        if self.state not in P.MANUAL_STATES or self.manual:
            self.get_logger().warning(f"수동 조작 거부: 지금 상태({self.state})에서는 할 수 없음")
            return
        if command == "home":
            self.manual = self.manual_job("홈 위치로 이동", 2.0)
        elif command == "gripper_open":
            self.manual = self.manual_job("그리퍼 열기", 0.6, grip=False)
        elif command == "gripper_close":
            self.manual = self.manual_job("그리퍼 닫기", 0.6, grip=True)

    def manual_job(self, text, sec, grip=None):
        self.action = f"[수동] {text}"
        t = 0.0
        while t < sec:
            yield
            t += self.dt * self.speed * self.speed_pct / 100.0
        if grip is not None:
            self.gripper_closed = grip
        if text.startswith("홈"):
            self.height = PROBE_START_H
        self.action = f"[수동] {text} 완료"

    def abort(self, new_state):
        """정지/비상정지: 진행 결과는 유지하고, 하던 일은 처음 상태로 되돌린다."""
        self.job = None
        self.ext_alarm = None
        for i, c in enumerate(self.cells):
            if c in (P.CELL_DOING, P.CELL_FAIL):
                if c == P.CELL_FAIL:
                    self.fail -= 1
                self.cells[i] = P.CELL_WAIT
        self.stage_st = [P.S_WAIT if s in (P.S_DOING, P.S_ALARM) else s for s in self.stage_st]
        if self.tool != "보관":
            self.tool = "집음 (정지)"
        prev = self.state
        self.state = new_state
        if new_state == P.STOPPED and not (self.plan and self.calib):
            self.state = P.IDLE
        if prev == P.CALIB or self.alarm_prev == P.CALIB and prev == P.ALARM:
            self.action = "보정 중단 (이전 값 유지)"
        else:
            self.action = "정지됨" if new_state == P.STOPPED else "비상정지"
        self.force, self.phase, self.flat_prog = 0.0, "", 0.0
        self.alarm = None
        self.alarm_prev = None
        self.stock_cur = self.place_cur = self.insp_cur = -1

    # ------------------------------------------------------------------ 진행
    def tick(self):
        # E14: 자동 운전 중 HMI 신호가 끊기면 지금 동작을 멈추고 일시정지 (다시 연결되면 [재개])
        if (self.use_heartbeat and self.state == P.RUNNING and self.last_hb
                and time.time() - self.last_hb > P.HEARTBEAT_TIMEOUT):
            self.state = P.PAUSED
            self.force = 0.0
            self.action = "[E14] HMI 연결 끊김 → 일시정지"
            self.get_logger().warning(self.action)
        if self.state in (P.RUNNING, P.CALIB) and self.job:
            try:
                next(self.job)
            except StopIteration:
                self.job = None
        elif self.manual:
            try:
                next(self.manual)
            except StopIteration:
                self.manual = None
        self.publish()

    def wait(self, sec, fn=None):
        """sec 초 동안 진행 (일시정지 중에는 tick 이 안 불려서 시간도 멈춤). fn(x: 0~1) 로 값 갱신."""
        t = 0.0
        while t < sec:
            if self.ext_alarm:                      # 안전 감시가 멈춤 → 알람, 재시도하면 이 동작을 처음부터
                code, msg = self.ext_alarm
                self.ext_alarm = None
                yield from self.raise_alarm(code, msg, ["retry"])
                t = 0.0
            if fn:
                fn(t / sec)
            yield
            t += self.dt * self.speed * self.speed_pct / 100.0
        if fn:
            fn(1.0)

    def raise_alarm(self, code, msg, actions, cell=None, value=None, limit=None, unit=""):
        """알람을 띄우고 사용자의 선택을 기다린다. 선택한 키를 돌려준다."""
        self.alarm_prev = self.state if self.state in (P.RUNNING, P.CALIB) else P.RUNNING
        self.state = P.ALARM
        self.alarm_id += 1
        self.alarm = {"id": self.alarm_id, "code": code, "msg": msg, "actions": actions + ["stop"],
                      "cell": cell, "value": None if value is None else round(float(value), 2),
                      "limit": None if limit is None else round(float(limit), 2), "unit": unit}
        if self.stage >= 0:
            self.stage_st[self.stage] = P.S_ALARM
        self.force = 0.0
        self.pending = None
        self.get_logger().warning(f"[{code}] {msg}")
        while self.pending is None:
            yield
        act, self.pending, self.alarm = self.pending, None, None
        if self.stage >= 0:
            self.stage_st[self.stage] = P.S_DOING
        return act

    def probe(self, target_h, contact=True):
        """위에서 눌러 내려가며 높이 측정 (접촉하면 힘이 PROBE_LIMIT 까지 올라감)."""
        self.force_limit = PROBE_LIMIT_N * 1.5

        def down(x):
            self.height = PROBE_START_H - (PROBE_START_H - target_h) * min(1.0, x / 0.8)
            self.force = (PROBE_LIMIT_N * (x - 0.8) / 0.2 if contact and x > 0.8 else 0.0) + random.uniform(-0.2, 0.2)
        yield from self.wait(1.0, down)
        self.force = 0.0
        self.height = PROBE_START_H

    def set_stage(self, i):
        self.stage = i
        self.stage_st[i] = P.S_DOING

    def end_stage(self, i):
        self.stage_st[i] = P.S_DONE

    # ------------------------------------------------------------------ 공정
    def calib_job(self):
        """기준 높이 보정 (SR-F02). 접촉 실패나 중단이면 새 값을 저장하지 않는다."""
        while True:
            self.action = "보정: 바닥 기준 높이 측정"
            if self.chance(0.05):
                yield from self.probe(-5.0, contact=False)
                act = yield from self.raise_alarm("PROBE_TIMEOUT", "보정: 바닥 측정 시간 안에 접촉 없음",
                                                  ["retry"], value=PROBE_TIMEOUT_S, limit=PROBE_TIMEOUT_S, unit="s")
                continue
            yield from self.probe(0.0)
            floor_z = round(random.gauss(5.0, 0.05), 2)
            self.action = "보정: 기준 블록 두께 측정"
            yield from self.probe(20.0)
            new = {"floor_z": floor_z, "block_t": round(random.gauss(20.0, 0.05), 2)}
            if self.calib and self.chance(0.3):          # 가상: 이전 값과 크게 다름
                new["floor_z"] = round(new["floor_z"] + random.choice([-1, 1]) * random.uniform(0.8, 1.5), 2)
            if self.calib:
                diff = abs(new["floor_z"] - self.calib["floor_z"])
                if diff > CALIB_DIFF_MM:
                    act = yield from self.raise_alarm(
                        "CALIB_INVALID", f"바닥 기준이 이전 값과 {diff:.2f}mm 다릅니다 "
                        f"({self.calib['floor_z']:.2f} → {new['floor_z']:.2f}). 맵이 움직였는지 확인",
                        ["redo", "use"], value=diff, limit=CALIB_DIFF_MM, unit="mm")
                    if act == "redo":
                        continue
            self.calib = new
            break
        self.action = "보정 완료"
        self.state = P.READY if self.plan else P.IDLE
        if self.stage_st != [P.S_WAIT] * 4:
            self.state = P.STOPPED

    def main_job(self):
        stages = [self.stage_stock, self.stage_flat, self.stage_place, self.stage_inspect]
        for i, fn in enumerate(stages):
            if self.stage_st[i] != P.S_DONE:
                self.set_stage(i)
                yield from fn()
                self.end_stage(i)
        self.stage = -1
        self.state = P.DONE
        self.action = "시공 완료"
        self.get_logger().info(f"시공 완료: 완료 {self.ok}, 건너뜀 {self.skip}")

    def next_slot(self):
        """다음에 집을 기둥. pick_next 부터 돌아가며 블록이 있는 첫 기둥 (빈 기둥·측정 실패는 건너뜀)."""
        n = len(self.counts)
        for k in range(n):
            i = (self.pick_next + k) % n
            if self.counts[i]:
                return i
        return None

    def need_blocks(self):
        return sum(1 for c in self.cells if c in (P.CELL_WAIT, P.CELL_FAIL))

    # ① 적재대 확인
    def stage_stock(self):
        t = self.calib["block_t"]
        while True:
            i = 0
            while i < len(self.stock_true):
                self.stock_cur = i
                self.action = f"적재대 {i + 1}번 기둥 높이 측정"
                h_true = self.stock_true[i] * t + random.gauss(0, 0.15)
                if self.chance(0.04):           # 측정 중 접촉이 안 잡힘
                    yield from self.probe(-5.0, contact=False)
                    act = yield from self.raise_alarm(
                        "PROBE_TIMEOUT", f"적재대 {i + 1}번 기둥: 측정 시간 안에 접촉 없음", ["retry", "skip"],
                        value=PROBE_TIMEOUT_S, limit=PROBE_TIMEOUT_S, unit="s")
                    if act == "skip":           # 측정 실패: 0개로 세지 않는다 (SR-F03)
                        self.heights[i], self.counts[i], self.slot_fail[i] = None, None, True
                        i += 1
                    continue
                yield from self.probe(max(h_true, 0.0))
                self.heights[i] = round(max(h_true, 0.0), 1)
                self.counts[i] = int(round(self.heights[i] / t))
                self.slot_fail[i] = False
                i += 1
            self.stock_cur = -1
            have, need = sum(c or 0 for c in self.counts), self.need_blocks()
            cap = len(self.stock_true) * self.max_stack     # 적재대에 한 번에 올릴 수 있는 최대 개수
            if have >= min(need, cap):
                extra = f", 모자란 {need - have}개는 설치 중 보충" if have < need else ""
                self.action = f"적재대 확인 완료: {have}개 (필요 {need}개{extra})"
                return
            act = yield from self.raise_alarm(
                "NO_STOCK", f"적재대 블록 부족: {have}개 / 필요 {need}개. 로봇 정지 상태에서 블록을 채운 뒤 [보충 후 재측정]",
                ["remeasure"], value=have, limit=need, unit="개")
            if act == "remeasure":              # 가상: 사람이 블록을 채웠다고 가정
                self.stock_true = self.fill_stock(need - sum(self.stock_true) + 2, self.stock_true)

    # ② 바닥 평탄화
    def stage_flat(self):
        passes, f = self.plan["passes"], self.plan["flat_force"]
        while True:
            self.tool = "집는 중"
            self.action = "평탄화 판 집기"
            yield from self.wait(1.2)
            if self.chance(0.06):
                self.tool = "보관"
                yield from self.raise_alarm("GRIP_FAIL", "평탄화 판 집기 실패 (그리퍼 닫힘 신호 없음)", ["retry"])
                continue
            break
        self.tool = "집음"
        self.gripper_closed = True
        self.force_limit = f * 1.5
        while self.pass_done < passes:
            p = self.pass_done
            self.action = f"평탄화 {p + 1}/{passes}회: {f:.0f}N 으로 누르며 이동"
            over = self.chance(0.06)

            def sweep(x):
                self.flat_prog = x
                self.height = 0.0
                self.force = f + random.gauss(0, f * 0.06) + (f * 0.8 * (x - 0.5) / 0.2 if over and x > 0.5 else 0)
            yield from self.wait(2.5 if not over else 1.6, sweep)
            if over:
                self.flat_prog = 0.0
                yield from self.raise_alarm("FORCE_OVER", f"평탄화 {p + 1}회차: 힘 한계 초과 (바닥에 걸림)", ["retry"],
                                            value=f * 1.5 + random.uniform(0.5, 3), limit=f * 1.5, unit="N")
                continue
            self.pass_done += 1
            self.flat_prog = 0.0
        self.force = 0.0
        self.height = PROBE_START_H
        self.tool = "반납 중"
        self.action = "평탄화 판 반납"
        yield from self.wait(1.2)
        self.gripper_closed = False
        self.tool = "보관"

    # ③ 블록 설치
    def stage_place(self):
        t = self.calib["block_t"]
        for k, idx in enumerate(P.plan_order(self.plan)):
            no = k + 1
            if self.cells[idx] in (P.CELL_DONE, P.CELL_SKIP):
                continue
            while True:
                slot = self.next_slot()
                if slot is None:
                    need = self.need_blocks()
                    yield from self.raise_alarm(
                        "NO_STOCK", "적재대가 비었습니다. 로봇 정지 상태에서 블록을 채운 뒤 [보충 후 재측정]",
                        ["remeasure"], value=0, limit=need, unit="개")
                    self.stock_true = self.fill_stock(need + 2, self.stock_true)
                    for i in range(len(self.stock_true)):
                        self.stock_cur = i
                        self.action = f"적재대 {i + 1}번 기둥 재측정"
                        yield from self.probe(self.stock_true[i] * t)
                        self.heights[i] = round(max(0.0, self.stock_true[i] * t + random.gauss(0, 0.15)), 1)
                        self.counts[i] = self.stock_true[i]
                        self.slot_fail[i] = False
                    self.stock_cur = -1
                    continue
                break

            self.place_cur = idx
            self.cells[idx] = P.CELL_DOING
            self.stock_cur = slot
            self.phase = "집기"
            self.action = f"{no}번 칸: 적재대 {slot + 1}번 기둥에서 집기"
            yield from self.wait(1.2)
            self.gripper_closed = True
            self.pick_next = (slot + 1) % len(self.counts)
            self.stock_true[slot] -= 1                  # 집기에 성공한 기둥에서만 한 장 차감 (SR-F05)
            self.counts[slot] -= 1
            self.heights[slot] = round(self.counts[slot] * t, 1)
            self.stock_cur = -1
            if self.chance(0.02):                       # 이동 전 좌표 검사 실패 (E10): 움직이지 않음
                x = random.choice([float("nan"), WORK_X_MM[1] + random.uniform(20, 80)])
                yield from self.raise_alarm(
                    "TARGET_INVALID", f"{no}번 칸 목표 좌표 이상 (x = {x:.1f} mm, 작업 영역 {WORK_X_MM[0]:.0f}~"
                    f"{WORK_X_MM[1]:.0f} mm). 이동하지 않았습니다. 계획·보정 값을 확인하세요", [], cell=no)
            self.phase = "이동"
            self.action = f"{no}번 칸: 설치 위치로 이동"
            yield from self.wait(1.0)
            while True:
                self.phase = "내려놓기"
                self.action = f"{no}번 칸: 내려놓기"
                yield from self.wait(0.8, lambda x: setattr(self, "height", 30.0 * (1 - x) + t))
                self.phase = "누르기"
                self.action = f"{no}번 칸: 밀착 (힘 제어)"
                self.force_limit = PLACE_LIMIT_N
                bad = self.chance(0.10)
                peak = PLACE_LIMIT_N + random.uniform(0.5, 3.0)

                def press(x):
                    self.force = (min(peak, 45 * x * x) if bad else 12 * math.sin(math.pi * x)) \
                        + random.uniform(-0.6, 0.6)
                yield from self.wait(1.2 if not bad else 0.9, press)
                if bad:
                    self.cells[idx] = P.CELL_FAIL
                    self.fail += 1
                    act = yield from self.raise_alarm(
                        "INSERT_FAIL", f"{no}번 칸 밀착 반력 {peak:.1f} N > 한계 {PLACE_LIMIT_N:.0f} N (옆 블록과 간섭)",
                        ["retry", "skip"], cell=no, value=peak, limit=PLACE_LIMIT_N, unit="N")
                    if act == "skip":
                        self.cells[idx] = P.CELL_SKIP
                        self.skip += 1
                        self.gripper_closed = False
                        break
                    self.cells[idx] = P.CELL_DOING
                    continue
                self.cells[idx] = P.CELL_DONE
                self.ok += 1
                self.gripper_closed = False
                break
            self.force, self.phase, self.height = 0.0, "", PROBE_START_H
        self.place_cur = -1

    # ④ 단차 검사
    def stage_inspect(self):
        t, tol = self.calib["block_t"], self.plan["tol"]
        for k, idx in enumerate(P.plan_order(self.plan)):
            no = k + 1
            if self.cells[idx] != P.CELL_DONE:              # 실패·건너뜀으로 빈 칸 = 미설치 (SR-F13)
                self.judge[idx] = P.J_NOT_INST
                continue
            if self.judge[idx] in (P.J_PASS, P.J_ACCEPT, P.J_MEAS_FAIL):
                continue
            self.insp_cur = idx
            dz = random.gauss(0, tol * 0.3)
            if self.chance(0.12):
                dz = random.choice([-1, 1]) * random.uniform(tol * 1.4, tol * 2.5)
            while True:
                self.action = f"{no}번 칸 윗면 높이 측정"
                if self.chance(0.03):                      # 접촉 실패 → 측정 실패 (합격으로 기록하지 않음)
                    yield from self.probe(-5.0, contact=False)
                    act = yield from self.raise_alarm(
                        "PROBE_TIMEOUT", f"{no}번 칸 윗면: 측정 시간 안에 접촉 없음", ["retry", "skip"],
                        cell=no, value=PROBE_TIMEOUT_S, limit=PROBE_TIMEOUT_S, unit="s")
                    if act == "skip":
                        self.judge[idx] = P.J_MEAS_FAIL
                        self.dz[idx] = None
                        break
                    continue
                yield from self.probe(t + dz)
                self.dz[idx] = round(dz, 2)
                if abs(dz) <= tol:
                    self.judge[idx] = P.J_PASS
                    break
                self.judge[idx] = P.J_FAIL
                act = yield from self.raise_alarm(
                    "STEP_FAIL", f"{no}번 칸 단차 {dz:+.2f} mm (허용 ±{tol:.1f} mm)",
                    ["repress", "replace", "accept"], cell=no, value=dz, limit=tol, unit="mm")
                if act == "accept":                         # 자동 합격과 구분해 기록 (SR-F12)
                    self.judge[idx] = P.J_ACCEPT
                    break
                if act == "repress":
                    self.action = f"{no}번 칸 다시 눌러 넣기"
                    self.force_limit = PLACE_LIMIT_N
                    yield from self.wait(1.2, lambda x: setattr(self, "force", 15 * math.sin(math.pi * x)))
                    dz = dz * 0.25 if dz > 0 else dz * 0.9      # 튀어나온 건 눌리고, 꺼진 건 그대로
                else:
                    self.action = f"{no}번 칸 빼고 다시 설치"
                    yield from self.wait(3.0)
                    dz = random.gauss(0, tol * 0.3)
        self.insp_cur = -1
        self.force = 0.0

    # ------------------------------------------------------------------ 발행
    def resume_point(self):
        """정지 후 [시작]하면 이어서 할 단계·칸 (SR-F14)."""
        if not self.plan or self.state not in (P.STOPPED, P.PAUSED, P.ALARM):
            return None
        st = next((i for i, s in enumerate(self.stage_st) if s != P.S_DONE), None)
        if st is None:
            return None
        cell = None
        if st == 2:
            cell = next((k + 1 for k, i in enumerate(P.plan_order(self.plan))
                         if self.cells[i] not in (P.CELL_DONE, P.CELL_SKIP)), None)
        return {"stage": st, "cell": cell}

    def publish(self):
        msg = String()
        n_slot = len(self.heights)
        msg.data = json.dumps({
            "state": self.state, "stage": self.stage, "stage_st": self.stage_st, "action": self.action,
            "calib": self.calib, "plan": self.plan, "plan_result": self.plan_result,
            "stock": {"rows": self.stock_rows, "cols": self.stock_cols, "heights": self.heights,
                      "counts": self.counts, "current": self.stock_cur, "need": self.need_blocks(),
                      "measured": [self.heights[i] is not None for i in range(n_slot)],
                      "failed": self.slot_fail, "measuring": self.stock_cur >= 0 and self.stage == 0,
                      "max_stack": self.max_stack, "next": self.next_slot() if self.stage == 2 or
                      (self.stage_st[1] == P.S_DONE and self.stage_st[2] != P.S_DONE) else None},
            "flat": {"pass_done": self.pass_done, "passes": self.plan["passes"] if self.plan else 0,
                     "progress": round(self.flat_prog, 3), "tool": self.tool},
            "place": {"cells": self.cells, "current": self.place_cur, "phase": self.phase},
            "inspect": {"dz": self.dz, "judge": self.judge, "current": self.insp_cur},
            "force": round(self.force, 2), "force_limit": self.force_limit,
            "force_warn": round(self.force_limit * P.FORCE_WARN_RATIO, 1), "height": round(self.height, 1),
            "alarm": self.alarm, "ok": self.ok, "fail": self.fail, "skip": self.skip,
            "robot_state": {P.RUNNING: "MOVING", P.CALIB: "MOVING", P.ESTOP: "EMERGENCY_STOP"}.get(
                self.state, "MOVING" if self.manual else "STANDBY"),
            "speed_pct": self.speed_pct, "gripper_closed": self.gripper_closed,
            "resume": self.resume_point(), "config_error": self.config_error,
        }, ensure_ascii=False)
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = PavingTaskSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
