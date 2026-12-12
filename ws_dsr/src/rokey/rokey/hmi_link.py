#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
로봇 작업 스크립트 <-> 제어 HMI(paving_hmi) 연결.

paving_hmi/protocol.py 약속을 따른다 (std_msgs/String 에 JSON):
  /paving/status  작업 -> HMI, 10 Hz  (상태, 단계, 적재대, 칸 진행, 힘, 알람)
  /paving/cmd     HMI -> 작업        (start / pause / resume / stop / estop / guard_stop ...)

DSR_ROBOT2 노드와 섞이지 않게 **별도 노드를 별도 스레드**에서 돌린다.
  - 로봇 동작(DSR 함수)은 여기서 부르지 않는다. 예외: 비상정지 때 move_stop 서비스만 이 노드의 클라이언트로 부름
  - 작업 스크립트는 checkpoint() 를 동작 사이마다 불러서 일시정지/정지를 따른다

1단계 범위 (2026-12-12)
  - 계획·기준 측정은 고정값으로 미리 채움 -> HMI 에서 바로 [시작] 가능
  - 공정: ① 적재대 확인(실제 측정) -> ② 평탄화(아직 없음, 건너뜀) -> ③ 블록 설치(실제) -> ④ 단차 검사(아직 없음, 건너뜀)
  - 일시정지/재개: 다음 동작 전에 멈춤 / 정지: 다음 동작 전에 작업 끝냄
  - 비상정지·UI 안전 감시 정지·두산 오류: move_stop + 작업 끝냄
  - 이어서 하기 (F14 1단계): 정지/알람 뒤에도 노드가 살아 있고, [시작]을 다시 누르면 끝난 칸은 건너뛰고 이어서 함
    (노드를 껐다 켜면 처음부터. 파일 저장은 2단계)
  - HMI 연결 신호(heartbeat, E14), 알람 선택(재시도/건너뛰기), 수동 조작(홈/그리퍼)은 아직 안 받음
"""
import json
import threading
import time

from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import String

CMD_TOPIC = "/paving/cmd"
STATUS_TOPIC = "/paving/status"

# 상태 / 단계 / 칸 상태 (paving_hmi/protocol.py 와 같은 값)
IDLE, READY, RUNNING, PAUSED, ALARM, STOPPED, DONE, ESTOP = (
    "IDLE", "READY", "RUNNING", "PAUSED", "ALARM", "STOPPED", "DONE", "ESTOP")
S_WAIT, S_DOING, S_DONE, S_ALARM = 0, 1, 2, 3
CELL_WAIT, CELL_DOING, CELL_DONE, CELL_FAIL, CELL_SKIP = 0, 1, 2, 3, 4
J_NONE = 0
FORCE_WARN_RATIO = 0.7


def install_order(rows, cols):
    """HMI 의 칸 번호 순서 (protocol.install_order, 인도 한 곳). n번째로 놓는 블록 -> HMI 칸 인덱스."""
    order = []
    for r in range(rows):
        cs = range(cols) if r % 2 == 0 else range(cols - 1, -1, -1)
        order += [r * cols + c for c in cs]
    return order


class StopJob(Exception):
    """HMI 에서 정지/비상정지/안전 정지가 와서 작업을 끝냄."""


class HmiLink:
    def __init__(self, robot_id, n_cells, rows, cols, stock_rows, stock_cols, max_stack,
                 calib, wait_start, logger):
        import rclpy
        self.log = logger
        self.lock = threading.Lock()
        self.node = rclpy.create_node("paving_task_hmi_link")      # DSR 노드와 다른 노드
        self.pub = self.node.create_publisher(String, STATUS_TOPIC, 10)
        self.node.create_subscription(String, CMD_TOPIC, self.on_cmd, 10)

        # 비상정지용 move_stop (이 노드의 클라이언트, 이 스레드의 executor 가 응답을 받음)
        self.stop_cli = None
        try:
            from dsr_msgs2.srv import MoveStop
            self.MoveStop = MoveStop
            self.stop_cli = self.node.create_client(MoveStop, f"/{robot_id}/dsr_controller2/motion/move_stop")
        except ImportError:
            self.log.warn("[HMI] dsr_msgs2 없음 -> 비상정지 때 move_stop 을 못 부름")

        self.order = install_order(rows, cols)
        n_slot = stock_rows * stock_cols
        self.plan = {"area": "upper", "rows": rows, "cols": cols, "pattern": "grid",
                     "passes": 1, "flat_force": 20.0, "tol": 1.0}
        self.st = {
            "state": READY if wait_start else RUNNING, "stage": -1, "stage_st": [S_WAIT] * 4,
            "action": "HMI [시작]을 기다리는 중" if wait_start else "시작",
            "calib": calib, "plan": self.plan, "plan_result": None,
            "stock": {"rows": stock_rows, "cols": stock_cols, "heights": [None] * n_slot,
                      "counts": [None] * n_slot, "current": -1, "need": n_cells,
                      "measured": [False] * n_slot, "failed": [False] * n_slot, "measuring": False,
                      "max_stack": max_stack, "next": None},
            "flat": {"pass_done": 0, "passes": 0, "progress": 0.0, "tool": "보관"},
            "place": {"cells": [CELL_WAIT] * (rows * cols), "current": -1, "phase": ""},
            "inspect": {"dz": [None] * (rows * cols), "judge": [J_NONE] * (rows * cols), "current": -1},
            "force": 0.0, "force_limit": 0.0, "force_warn": 0.0, "height": 0.0,
            "alarm": None, "ok": 0, "fail": 0, "skip": 0, "robot_state": "STANDBY",
            "speed_pct": 100.0, "gripper_closed": False, "resume": None, "config_error": None,
        }
        self.started = threading.Event()
        if not wait_start:
            self.started.set()
        self.stop_reason = None         # None 이면 계속, 문구가 있으면 다음 checkpoint 에서 StopJob
        self.alarm_id = 0

        self.node.create_timer(0.1, self.publish)
        self.exe = SingleThreadedExecutor()
        self.exe.add_node(self.node)
        self.thread = threading.Thread(target=self._spin, daemon=True)
        self.thread.start()
        self.log.info(f"[HMI] 연결 시작: {STATUS_TOPIC} 발행, {CMD_TOPIC} 수신"
                      + (" / HMI [시작]을 누르면 작업 시작" if wait_start else " / 바로 작업 시작"))

    def _spin(self):
        try:
            self.exe.spin()
        except Exception as e:          # 종료 중 예외는 무시
            self.log.debug(f"[HMI] spin 끝: {e}")

    # ------------------------------------------------------------------ HMI -> 작업
    def on_cmd(self, msg):
        try:
            c = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        cmd = c.get("cmd")
        if cmd == "heartbeat":
            return
        self.log.info(f"[HMI] 명령: {cmd} {c.get('name', c.get('command', ''))}")
        with self.lock:
            s = self.st
            if cmd == "start" and s["state"] in (READY, STOPPED):
                s["action"] = "시작" if s["state"] == READY else "이어서 하기 시작"
                self.stop_reason = None
                s["alarm"] = None
                s["state"] = RUNNING
                self.started.set()
            elif cmd == "start" and s["state"] == DONE:
                s["action"] = "모두 끝났습니다. 새로 하려면 작업 노드를 다시 실행하세요"
            elif cmd == "pause" and s["state"] == RUNNING:
                s["state"] = PAUSED
                s["action"] = "일시정지: 지금 동작이 끝나면 멈춥니다"
            elif cmd == "resume" and s["state"] == PAUSED:
                s["state"] = RUNNING
            elif cmd == "stop" and s["state"] in (READY, RUNNING, PAUSED, ALARM):
                self._request_stop("HMI [정지]")
            elif cmd == "estop":
                self._call_move_stop()
                self._request_stop("HMI 비상정지", ESTOP,
                                   {"code": "E-STOP", "actions": [],
                                    "msg": "비상정지 버튼이 눌렸습니다. 주변을 확인하고 TP 비상정지를 푼 뒤 작업 노드를 다시 실행"})
            elif cmd in ("guard_stop", "robot_fault", "robot_error", "robot_disconnected"):
                code, text = {
                    "guard_stop": ("GUARD_STOP", "UI 안전 감시가 로봇을 멈춤"),
                    "robot_fault": ("ROBOT_FAULT", "두산 안전 정지"),
                    "robot_error": ("ROBOT_ERROR", "두산 오류"),
                    "robot_disconnected": ("ROBOT_LINK", "로봇 연결 끊김"),
                }[cmd]
                if s["state"] in (RUNNING, PAUSED):
                    self._request_stop(text, ALARM,
                                       {"code": code, "actions": ["stop"],
                                        "msg": f"{text}: {c.get('msg', '')}. 작업을 끝냈습니다. 원인 확인 후 작업 노드를 다시 실행"})
            elif cmd == "reset" and s["state"] == ESTOP:
                s["alarm"] = None
                s["state"] = STOPPED
            elif cmd == "action" and s["state"] == ALARM and c.get("name") == "stop":
                s["alarm"] = None
                s["state"] = STOPPED
            elif cmd == "plan":
                s["plan_result"] = {"accepted": True, "need": len(self.order),
                                    "msg": f"지금은 고정 배치 {self.plan['rows']}줄 x {self.plan['cols']}칸 "
                                           f"({len(self.order)}개)만 지원합니다"}
            elif cmd in ("calibrate", "control"):
                s["action"] = f"'{cmd}'는 아직 로봇 노드에서 지원하지 않습니다"

    def _request_stop(self, why, state=STOPPED, alarm=None):
        """lock 잡은 상태에서 부름."""
        self.stop_reason = why
        self.st["state"] = state
        self.st["action"] = f"{why} -> 작업을 끝냅니다"
        if alarm:
            self.alarm_id += 1
            self.st["alarm"] = {"id": self.alarm_id, "cell": None, "value": None, "limit": None,
                                "unit": "", **alarm}

    def _call_move_stop(self):
        if self.stop_cli is None or not self.stop_cli.service_is_ready():
            self.log.error("[HMI] move_stop 서비스 없음 -> TP 비상정지를 누르세요")
            return
        req = self.MoveStop.Request()
        req.stop_mode = 1               # DR_QSTOP (빠른 정지, 전원은 유지)
        self.stop_cli.call_async(req)   # 응답은 이 노드의 executor 가 받음
        self.log.warn("[HMI] 비상정지 -> move_stop 보냄")

    # ------------------------------------------------------------------ 작업 -> HMI
    def wait_start(self):
        """HMI [시작] 을 기다림 (처음 + 정지 뒤 이어서 하기). 한 번 쓰면 다음 [시작] 까지 다시 기다림."""
        while not self.started.wait(0.2):
            pass
        self.started.clear()

    def checkpoint(self):
        """동작 사이마다 부름: 일시정지면 기다리고, 정지면 StopJob."""
        while True:
            with self.lock:
                if self.stop_reason:
                    raise StopJob(self.stop_reason)
                if self.st["state"] != PAUSED:
                    return
            time.sleep(0.1)

    def update(self, **kw):
        with self.lock:
            self.st.update(kw)

    def stage(self, i, text=None):
        with self.lock:
            self.st["stage"] = i
            self.st["stage_st"][i] = S_DOING
            if text:
                self.st["action"] = text

    def stage_done(self, i, text=None):
        with self.lock:
            self.st["stage_st"][i] = S_DONE
            if text:
                self.st["action"] = text

    def stock(self, i=None, count=None, height=None, failed=None, current=None, nxt="keep", measuring=None):
        with self.lock:
            st = self.st["stock"]
            if i is not None:
                if count is not None or failed is not None:
                    st["counts"][i] = count
                    st["heights"][i] = None if height is None else round(height, 1)
                    st["measured"][i] = height is not None
                    st["failed"][i] = bool(failed)
            if current is not None:
                st["current"] = current
            if nxt != "keep":
                st["next"] = nxt
            if measuring is not None:
                st["measuring"] = measuring

    def cell(self, n, state, phase=None):
        """n번째(0부터)로 놓는 블록의 칸 상태."""
        idx = self.order[n]
        with self.lock:
            p = self.st["place"]
            p["cells"][idx] = state
            p["current"] = idx if state == CELL_DOING else -1
            if phase is not None:
                p["phase"] = phase
            if state == CELL_DONE:
                self.st["ok"] += 1
            elif state == CELL_FAIL:
                self.st["fail"] += 1

    def phase(self, text, action=None):
        with self.lock:
            self.st["place"]["phase"] = text
            if action:
                self.st["action"] = action

    def action(self, text):
        with self.lock:
            self.st["action"] = text

    def force(self, value, limit=None):
        with self.lock:
            self.st["force"] = round(float(value), 2)
            if limit is not None:
                self.st["force_limit"] = float(limit)
                self.st["force_warn"] = round(float(limit) * FORCE_WARN_RATIO, 1)

    def gripper(self, closed):
        with self.lock:
            self.st["gripper_closed"] = bool(closed)

    def alarm(self, code, msg, state=ALARM):
        with self.lock:
            self.alarm_id += 1
            self.st["alarm"] = {"id": self.alarm_id, "code": code, "msg": msg, "actions": ["stop"],
                                "cell": None, "value": None, "limit": None, "unit": ""}
            self.st["state"] = state

    def finish(self, state, text):
        with self.lock:
            if self.st["state"] not in (ESTOP, ALARM):
                self.st["state"] = state
            self.st["stage"] = -1
            self.st["action"] = text
            self.st["place"]["current"] = -1
            self.st["stock"]["current"] = -1
            self.st["force"] = 0.0

    def publish(self):
        with self.lock:
            s = dict(self.st)
            s["robot_state"] = {RUNNING: "MOVING", ESTOP: "EMERGENCY_STOP"}.get(s["state"], "STANDBY")
            data = json.dumps(s, ensure_ascii=False)
        self.pub.publish(String(data=data))

    def close(self):
        try:
            self.publish()              # 마지막 상태 한 번 더
            time.sleep(0.2)
            self.exe.shutdown(timeout_sec=1.0)
            self.node.destroy_node()
        except Exception:
            pass


class NullLink:
    """HMI 연결을 끈 경우 (-p hmi:=false): 모든 호출이 아무것도 안 함."""

    def __getattr__(self, name):
        return lambda *a, **k: None
