"""M0609 보도블럭 자동 시공 HMI (PyQt5 + ROS2). 화면 전용: 로봇 로직 없음.

비전이 없으므로 모든 판단은 로봇이 힘으로 눌러 잰 높이값이다 → 화면도 높이 맵 + 힘 그래프 중심.

화면 구성
  상단  : 작업 상태, 작업 노드/로봇 연결 표시, 비상정지
  단계줄: ① 적재대 확인 → ② 바닥 평탄화 → ③ 블록 설치 → ④ 단차 검사 → 완료
  왼쪽  : 시공 계획, 기준 보정, 운전 버튼 (자동 전용)
  가운데: 단계별 탭 (적재대 높이 맵 / 평탄화 진행 / 설치 맵 / 단차 맵)
  오른쪽: 로봇 상태, 힘 그래프, 알람(선택 버튼은 작업 노드가 보내준 것만 표시)
  아래  : 로그

ROS2: 발행 /paving/cmd, 구독 /paving/status, /dsr01/joint_states  (형식은 protocol.py)
"""
import json
import math
import signal
import sys
import time
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from PyQt5.QtCore import QRectF, Qt, QTimer
from PyQt5.QtGui import QColor, QFont, QPainter, QPen
from PyQt5.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QDoubleSpinBox, QFormLayout, QGridLayout, QGroupBox, QHBoxLayout,
    QLabel, QMainWindow, QMessageBox, QProgressBar, QPushButton, QSpinBox, QTabWidget, QTextEdit,
    QSlider, QVBoxLayout, QWidget,
)

from paving_hmi import protocol as P
from paving_hmi.guard import Guard

try:                                        # 두산 오류(E08)·연결 끊김(E09) 토픽
    from dsr_msgs2.msg import RobotDisconnection, RobotError
    HAVE_DSR_MSG = True
except ImportError:
    HAVE_DSR_MSG = False

DSR_ERROR_TOPIC = "/dsr01/error"
DSR_DISCONN_TOPIC = "/dsr01/robot_disconnection"
DSR_LEVEL = {1: "INFO", 2: "WARN", 3: "ERROR"}
DSR_GROUP = {1: "시스템", 2: "모션", 3: "TP", 4: "인버터", 5: "안전 제어기"}

LINK_TIMEOUT = 1.0   # 이 시간 동안 메시지가 없으면 연결 끊김 [s]
FONT = "NanumSquare"

GRAY, ORANGE, GREEN, RED, DARK = "#d5d8dc", "#f5b041", "#58d68d", "#ec7063", "#85929e"
CELL_COLOR = {P.CELL_WAIT: GRAY, P.CELL_DOING: ORANGE, P.CELL_DONE: GREEN, P.CELL_FAIL: RED, P.CELL_SKIP: DARK}
ACCEPT_C, MEASFAIL_C = "#d2b4de", "#f5cba7"
JUDGE_COLOR = {P.J_NONE: GRAY, P.J_PASS: GREEN, P.J_FAIL: RED, P.J_ACCEPT: ACCEPT_C,
               P.J_MEAS_FAIL: MEASFAIL_C, P.J_NOT_INST: DARK}
STATE_COLOR = {
    P.IDLE: "#d5d8dc", P.READY: "#2e86c1", P.CALIB: "#8e44ad", P.RUNNING: "#28b463", P.PAUSED: "#d4ac0d",
    P.ALARM: "#e67e22", P.STOPPED: "#7f8c8d", P.DONE: "#1e8449", P.ESTOP: "#c0392b",
}
STAGE_STYLE = {
    P.S_WAIT: ("#eaecee", "#7f8c8d"), P.S_DOING: ("#28b463", "white"),
    P.S_DONE: ("#a9dfbf", "#145a32"), P.S_ALARM: ("#e67e22", "white"),
}


# ============================================================================
# ROS2 노드
# ============================================================================
class HmiNode(Node):
    def __init__(self):
        super().__init__("paving_hmi")
        self.cmd_pub = self.create_publisher(String, P.CMD_TOPIC, 10)
        self.create_subscription(String, P.STATUS_TOPIC, self.on_status, 10)
        self.create_subscription(JointState, P.JOINT_TOPIC, self.on_joint, 10)
        self.status, self.status_time = None, 0.0
        # 재고 측정 노드 (paving_stock) 와 직접 주고받음
        self.stock_req_pub = self.create_publisher(String, P.STOCK_REQ_TOPIC, 10)
        self.create_subscription(String, P.STOCK_TOPIC, self.on_stock,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.stock_meas, self.stock_time = None, 0.0
        self.joint_deg, self.joint_time = None, 0.0
        self.guard = Guard(self)          # 사전 차단 감시 (두산 서비스 직접 호출)
        self.dsr_events = []              # ("error", RobotError) / ("disconnect", None)
        if HAVE_DSR_MSG:
            self.create_subscription(RobotError, DSR_ERROR_TOPIC, lambda m: self.dsr_events.append(("error", m)), 100)
            self.create_subscription(RobotDisconnection, DSR_DISCONN_TOPIC,
                                     lambda m: self.dsr_events.append(("disconnect", None)), 10)

    def send(self, cmd, **kw):
        msg = String()
        msg.data = json.dumps({"cmd": cmd, **kw}, ensure_ascii=False)
        self.cmd_pub.publish(msg)

    def on_status(self, msg):
        try:
            self.status = json.loads(msg.data)
            self.status_time = time.time()
        except json.JSONDecodeError:
            self.get_logger().error("잘못된 상태 메시지")

    def on_stock(self, msg):
        try:
            self.stock_meas = json.loads(msg.data)
            self.stock_time = time.time()
        except json.JSONDecodeError:
            self.get_logger().error("잘못된 재고 측정 메시지")

    def request_stock(self, need):
        self.stock_req_pub.publish(String(data=json.dumps({"need": need})))

    def on_joint(self, msg):
        if len(msg.position) >= 6:
            self.joint_deg = [math.degrees(p) for p in msg.position[:6]]
            self.joint_time = time.time()
            self.guard.on_joint(self.joint_deg, self.joint_time)


# ============================================================================
# 그림 위젯
# ============================================================================
class Led(QLabel):
    def __init__(self, text):
        super().__init__(text)
        self.set(False)

    def set(self, on):
        c = "#28b463" if on else "#c0392b"
        self.setStyleSheet(f"color: white; background: {c}; border-radius: 9px; padding: 4px 10px;")


class GridView(QWidget):
    """칸 격자 그림 (적재대 / 설치 / 단차 공용). 아래쪽이 로봇 쪽."""

    def __init__(self, empty_text):
        super().__init__()
        self.setMinimumSize(420, 300)
        self.empty_text = empty_text
        self.rows = self.cols = 0
        self.shift = False
        self.cells = []        # [(색, 글자)]
        self.current = -1

        self.areas = [""]      # 인도 이름 (양쪽이면 2개, 위쪽이 로봇에서 먼 쪽)

    def set_data(self, rows, cols, cells, current=-1, shift=False, areas=None):
        """rows x cols 는 인도 한 곳 크기. cells 는 인도 순서대로 rows*cols 씩."""
        self.rows, self.cols, self.cells, self.current, self.shift = rows, cols, cells, current, shift
        self.areas = areas or [""]
        self.update()

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor("#f4f6f7"))
        na = len(self.areas)
        if self.rows * self.cols == 0 or len(self.cells) < self.rows * self.cols * na:
            p.setPen(QColor("#7f8c8d"))
            p.drawText(self.rect(), Qt.AlignCenter, self.empty_text)
            return
        m, gap, band = 14, 6, (18 if any(self.areas) else 0)
        extra = 0.5 if self.shift else 0.0
        w = (self.width() - 2 * m - (self.cols - 1) * gap) / (self.cols + extra)
        free = self.height() - 2 * m - 24 - na * band - (na - 1) * 14 - (self.rows * na - 1) * gap
        h = min(free / (self.rows * na), w * 0.65)
        p.setPen(QColor("#5d6d7e"))
        p.drawText(QRectF(0, self.height() - 22, self.width(), 20), Qt.AlignCenter, "▼ 로봇 쪽")
        y = m
        for a, name in enumerate(self.areas):
            if band:
                p.setPen(QColor("#5d6d7e"))
                p.setFont(QFont(FONT, 9, QFont.Bold))
                p.drawText(QRectF(m, y, 300, band), Qt.AlignLeft | Qt.AlignVCenter, name)
                p.setFont(QFont(FONT, 10))
                y += band
            for r in range(self.rows):
                sx = (w + gap) / 2 if (self.shift and r % 2) else 0
                for c in range(self.cols):
                    i = a * self.rows * self.cols + r * self.cols + c
                    x = m + sx + c * (w + gap)
                    color, text = self.cells[i]
                    p.setBrush(QColor(color))
                    p.setPen(QPen(QColor("#1b4f72"), 4) if i == self.current else QPen(QColor("#909497"), 1))
                    p.drawRoundedRect(QRectF(x, y, w, h), 5, 5)
                    p.setPen(QColor("#17202a"))
                    p.drawText(QRectF(x, y, w, h), Qt.AlignCenter, text)
                y += h + gap
            y += 14


class StockView(QWidget):
    """적재 기둥 그림: 기둥마다 쌓인 블록 수 (눌러서 잰 높이 / 블록 두께)."""

    def __init__(self):
        super().__init__()
        self.setMinimumSize(420, 300)
        self.slots = []          # [(개수 또는 None, 높이 또는 None, 측정 실패)]
        self.current, self.max_stack, self.next = -1, 3, None

    def set_data(self, slots, current, max_stack, nxt=None):
        self.slots, self.current, self.max_stack, self.next = slots, current, max(max_stack, 1), nxt
        self.update()

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor("#f4f6f7"))
        n = len(self.slots)
        if not n:
            return
        m, gap = 20, 24
        W = (self.width() - 2 * m - (n - 1) * gap) / n
        top, bottom = m + 22, self.height() - m - 40
        cap = max(self.max_stack, max((c or 0 for c, _, _ in self.slots), default=0))
        bh = min((bottom - top) / cap, W * 0.45)
        for i, (cnt, h, failed) in enumerate(self.slots):
            x = m + i * (W + gap)
            p.setPen(QColor("#17202a"))
            p.setFont(QFont(FONT, 10, QFont.Bold))
            p.drawText(QRectF(x, m, W, 20), Qt.AlignCenter, f"기둥 {i + 1}" + ("  ◀ 다음" if i == self.next else ""))
            # 바닥판
            p.setBrush(QColor("#aab7b8"))
            p.setPen(Qt.NoPen)
            p.drawRect(QRectF(x - 4, bottom, W + 8, 6))
            if i == self.current:      # 측정 중
                p.setBrush(Qt.NoBrush)
                p.setPen(QPen(QColor("#1b4f72"), 3))
                p.drawRoundedRect(QRectF(x - 8, top - 4, W + 16, bottom - top + 14), 6, 6)
            for k in range(cnt or 0):
                p.setBrush(QColor(GREEN))
                p.setPen(QPen(QColor("#1e8449"), 1))
                p.drawRoundedRect(QRectF(x, bottom - (k + 1) * bh + 2, W, bh - 4), 4, 4)
            p.setFont(QFont(FONT, 10))
            if failed:
                text, color = "측정 실패", "#c0392b"
            elif cnt is None:
                text, color = "측정 전", "#7f8c8d"
            else:
                text, color = f"{cnt}개 · {h:.1f} mm" if h is not None else f"{cnt}개", "#17202a"
            p.setPen(QColor(color))
            p.drawText(QRectF(x - 10, bottom + 10, W + 20, 22), Qt.AlignCenter, text)


class FlatView(QWidget):
    """평탄화 영역을 위에서 본 그림: 판이 왼쪽 → 오른쪽으로 쓸고 지나간 정도."""

    def __init__(self):
        super().__init__()
        self.setMinimumSize(420, 300)
        self.passes, self.done, self.prog, self.tool, self.ratio = 0, 0, 0.0, "보관", 0.75

    def set_data(self, passes, done, prog, tool, ratio):
        self.passes, self.done, self.prog, self.tool, self.ratio = passes, done, prog, tool, ratio
        self.update()

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor("#f4f6f7"))
        if self.passes == 0:
            p.setPen(QColor("#7f8c8d"))
            p.drawText(self.rect(), Qt.AlignCenter, "시공 계획을 적용하세요")
            return
        m = 20
        W = self.width() - 2 * m
        H = min(self.height() - 2 * m - 60, W * self.ratio)
        area = QRectF(m, m, W, H)
        # 바닥: 평탄화 횟수만큼 진해짐
        level = self.done / self.passes
        base = QColor("#d7bde2").darker(100 + int(25 * level)) if level < 1 else QColor("#c39bd3")
        p.setBrush(QColor("#e5d3b3") if self.done == 0 else base)
        p.setPen(QPen(QColor("#7d6608"), 2, Qt.DashLine))
        p.drawRect(area)
        if self.prog > 0:   # 이번 회차에 쓸고 지나간 부분
            p.setBrush(QColor(195, 155, 211, 160))
            p.setPen(Qt.NoPen)
            p.drawRect(QRectF(m, m, W * self.prog, H))
            px = m + W * self.prog
            p.setBrush(QColor("#2c3e50"))
            p.drawRoundedRect(QRectF(px - 7, m - 8, 14, H + 16), 4, 4)   # 평탄화 판
        p.setPen(QColor("#17202a"))
        p.setFont(QFont(FONT, 13, QFont.Bold))
        p.drawText(area, Qt.AlignCenter, f"평탄화 {self.done} / {self.passes} 회")
        # 회차 표시
        p.setFont(QFont(FONT, 10))
        bw = min(60, (W - (self.passes - 1) * 6) / self.passes)
        for i in range(self.passes):
            c = GREEN if i < self.done else (ORANGE if i == self.done and self.prog > 0 else GRAY)
            p.setBrush(QColor(c))
            p.setPen(QPen(QColor("#909497"), 1))
            p.drawRoundedRect(QRectF(m + i * (bw + 6), m + H + 14, bw, 20), 4, 4)
        p.setPen(QColor("#17202a"))
        p.drawText(QRectF(m, m + H + 38, W, 20), Qt.AlignLeft, f"평탄화 판: {self.tool}")


class ForceGraph(QWidget):
    def __init__(self):
        super().__init__()
        self.setMinimumHeight(120)
        self.data = deque(maxlen=200)
        self.limit = 30.0
        self.warn = 21.0

    def add(self, v, limit, warn=None):
        self.data.append(v)
        self.limit = limit or self.limit
        self.warn = warn or self.limit * P.FORCE_WARN_RATIO
        self.update()

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor("#fdfefe"))
        W, H = self.width(), self.height()
        top = max(self.limit * 1.25, max(self.data, default=0) * 1.05, 1.0)
        wy = H - H * self.warn / top
        p.fillRect(QRectF(0, 0, W, wy), QColor(241, 196, 15, 28))      # 경고선 위 구간 옅게 표시
        p.setPen(QPen(QColor("#d4ac0d"), 1, Qt.DashLine))
        p.drawLine(0, int(wy), W, int(wy))
        p.drawText(W - 70, int(wy) - 3, f"경고 {self.warn:.0f}N")
        ly = H - H * self.limit / top
        p.setPen(QPen(QColor("#e74c3c"), 1, Qt.DashLine))
        p.drawLine(0, int(ly), W, int(ly))
        p.drawText(4, int(ly) - 3, f"정지 {self.limit:.0f}N")
        if len(self.data) < 2:
            return
        step = W / (self.data.maxlen - 1)
        pts = [(i * step, H - H * max(0.0, v) / top, v) for i, v in enumerate(self.data)]
        for (x1, y1, _), (x2, y2, v) in zip(pts, pts[1:]):
            c = "#c0392b" if v >= self.limit else "#e67e22" if v >= self.warn else "#2874a6"
            p.setPen(QPen(QColor(c), 2))
            p.drawLine(int(x1), int(y1), int(x2), int(y2))


# ============================================================================
# 메인 창
# ============================================================================
def alarm_title(a):
    """[E05 INSERT_FAIL] 18번 칸 · 31.2 N > 한계 30 N"""
    e = P.ALARM_E.get(a["code"])
    t = f"[{e + ' ' if e else ''}{a['code']}]"
    if a.get("cell"):
        t += f" {a['cell']}번 칸"
    if a.get("value") is not None and a.get("limit") is not None:
        u, v, lim = a.get("unit", ""), a["value"], a["limit"]
        if u == "개":
            t += f" · 보유 {v:g}개 / 필요 {lim:g}개"
        elif u == "mm":
            t += f" · {v:+g} mm (허용 ±{lim:g} mm)"
        else:
            t += f" · {v:g} {u} (한계 {lim:g} {u})"
    return t


class MainWindow(QMainWindow):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.last = {}            # 로그용 이전 값
        self.alarm_key = None
        self.popups = {}          # 종류별로 떠 있는 팝업 (alarm / link / done)
        self.setWindowTitle("M0609 보도블럭 자동 시공 HMI")
        self.resize(1360, 900)
        self.setFont(QFont(FONT, 10))

        root = QWidget()
        self.setCentralWidget(root)
        v = QVBoxLayout(root)
        v.addLayout(self.build_top())
        v.addLayout(self.build_stages())
        mid = QHBoxLayout()
        mid.addLayout(self.build_left(), 0)
        mid.addWidget(self.build_center(), 1)
        mid.addLayout(self.build_right(), 0)
        v.addLayout(mid, 1)
        v.addWidget(self.build_log(), 0)

        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(100)
        self.guard_timer = QTimer(self)          # 사전 차단 감시 20 Hz
        self.guard_timer.timeout.connect(self.guard_tick)
        self.guard_timer.start(50)
        self.hb_timer = QTimer(self)             # 작업 노드에 HMI 연결 신호 (끊기면 일시정지 E14)
        self.hb_timer.timeout.connect(lambda: self.node.send("heartbeat"))
        self.hb_timer.start(int(P.HEARTBEAT_SEC * 1000))
        self.log("INFO", "HMI 시작")

    # ---------------------------------------------------------------- 화면 구성
    def build_top(self):
        h = QHBoxLayout()
        title = QLabel("보도블럭 자동 시공")
        title.setFont(QFont(FONT, 18, QFont.Bold))
        self.lbl_state = QLabel("-")
        self.lbl_state.setFont(QFont(FONT, 15, QFont.Bold))
        self.lbl_state.setAlignment(Qt.AlignCenter)
        self.lbl_state.setMinimumWidth(240)
        self.led_task, self.led_robot = Led("작업 노드"), Led("로봇")
        self.btn_estop = QPushButton("비상정지")
        self.btn_estop.setMinimumSize(170, 60)
        self.btn_estop.setFont(QFont(FONT, 16, QFont.Bold))
        self.btn_estop.setStyleSheet("QPushButton { background: #c0392b; color: white; border-radius: 30px; }"
                                     "QPushButton:pressed { background: #922b21; }")
        self.btn_estop.clicked.connect(lambda: self.cmd("estop", "WARN", "비상정지"))
        for w in (title,):
            h.addWidget(w)
        h.addStretch(1)
        for w in (self.lbl_state, self.led_task, self.led_robot, self.btn_estop):
            h.addWidget(w)
        return h

    def build_stages(self):
        h = QHBoxLayout()
        self.stage_lbls = []
        names = [f"{'①②③④'[i]} {n}" for i, n in enumerate(P.STAGES)] + ["완료"]
        for i, n in enumerate(names):
            l = QLabel(n)
            l.setAlignment(Qt.AlignCenter)
            l.setMinimumHeight(36)
            l.setFont(QFont(FONT, 12, QFont.Bold))
            h.addWidget(l, 1)
            self.stage_lbls.append(l)
            if i < len(names) - 1:
                arrow = QLabel("➜")
                arrow.setStyleSheet("color: #909497; font-size: 18px;")
                h.addWidget(arrow)
        return h

    def build_left(self):
        v = QVBoxLayout()
        g = QGroupBox("시공 계획")
        f = QFormLayout(g)
        self.cb_area = QComboBox()
        for k, t in P.AREAS.items():
            self.cb_area.addItem(t, k)
        self.sp_rows = self.spin(1, P.MAX_ROWS, 3)
        self.sp_cols = self.spin(1, P.MAX_COLS, 4)
        self.lbl_need = QLabel("-")
        for w in (self.cb_area, self.sp_rows, self.sp_cols):
            (w.currentIndexChanged if isinstance(w, QComboBox) else w.valueChanged).connect(self.update_need)
        self.cb_pattern = QComboBox()
        for k, t in P.PATTERNS.items():
            self.cb_pattern.addItem(t, k)
        self.sp_passes = self.spin(1, 9, 3)
        self.sp_force = self.dspin(5, 60, 20, " N")
        self.sp_tol = self.dspin(0.2, 5, 1.0, " mm", 0.1)
        self.btn_plan = QPushButton("계획 적용")
        self.btn_plan.clicked.connect(self.apply_plan)
        rc = QWidget(); rl = QHBoxLayout(rc); rl.setContentsMargins(0, 0, 0, 0)
        rl.addWidget(self.sp_rows); rl.addWidget(QLabel("x")); rl.addWidget(self.sp_cols)
        rl.addWidget(self.lbl_need, 1)
        self.sp_rows.setToolTip("줄 (세로, 로봇에서 먼 줄부터)"); self.sp_cols.setToolTip("칸 (가로)")
        for label, w in [("설치 구역", self.cb_area), ("줄 x 칸", rc), ("패턴", self.cb_pattern),
                         ("평탄화 횟수", self.sp_passes), ("평탄화 힘", self.sp_force), ("단차 허용", self.sp_tol)]:
            f.addRow(label, w)
        f.addRow(self.btn_plan)
        self.update_need()
        v.addWidget(g)

        g2 = QGroupBox("기준 보정 (높이 판단의 기준)")
        f2 = QFormLayout(g2)
        self.lbl_floor, self.lbl_thick = QLabel("미측정"), QLabel("미측정")
        self.btn_calib = QPushButton("기준 측정")
        self.btn_calib.clicked.connect(lambda: self.cmd("calibrate", "INFO", "기준 측정 시작"))
        cw = QWidget(); cl = QHBoxLayout(cw); cl.setContentsMargins(0, 0, 0, 0)
        cl.addWidget(QLabel("바닥 Z")); cl.addWidget(self.lbl_floor); cl.addWidget(QLabel("두께")); cl.addWidget(self.lbl_thick)
        f2.addRow(cw)
        f2.addRow(self.btn_calib)
        v.addWidget(g2)

        g3 = QGroupBox("운전 (자동)")
        grid = QGridLayout(g3)
        self.btn_start = self.big_button("시작", "#28b463", lambda: self.cmd("start", "INFO", "자동 시공 시작"))
        self.btn_pause = self.big_button("일시정지", "#d4ac0d", lambda: self.cmd("pause", "INFO", "일시정지"))
        self.btn_resume = self.big_button("재개", "#2e86c1", lambda: self.cmd("resume", "INFO", "재개"))
        self.btn_stop = self.big_button("정지", "#7f8c8d", lambda: self.cmd("stop", "INFO", "정지"))
        grid.addWidget(self.btn_start, 0, 0)
        grid.addWidget(self.btn_pause, 0, 1)
        grid.addWidget(self.btn_resume, 1, 0)
        grid.addWidget(self.btn_stop, 1, 1)
        self.btn_reset = QPushButton("비상정지 해제")
        self.btn_reset.clicked.connect(lambda: self.cmd("reset", "WARN", "비상정지 해제"))
        grid.addWidget(self.btn_reset, 2, 0, 1, 2)
        self.lbl_hint = QLabel("")
        self.lbl_hint.setWordWrap(True)
        self.lbl_hint.setStyleSheet("color: #5d6d7e;")
        self.lbl_hint.setFont(QFont(FONT, 9))
        self.lbl_hint.setMinimumHeight(48)
        self.lbl_hint.setAlignment(Qt.AlignLeft | Qt.AlignTop)
        grid.addWidget(self.lbl_hint, 3, 0, 1, 2)
        v.addWidget(g3)

        g4 = QGroupBox("속도 · 수동")
        gl = QGridLayout(g4)
        self.sl_speed = QSlider(Qt.Horizontal)
        self.sl_speed.setRange(10, 100)
        self.sl_speed.setSingleStep(10)
        self.sl_speed.setPageStep(10)
        self.sl_speed.setValue(100)
        self.lbl_speed = QLabel("100 %")
        self.sl_speed.valueChanged.connect(lambda x: self.lbl_speed.setText(f"{x} %"))
        self.sl_speed.sliderReleased.connect(self.send_speed)
        self.sl_speed.setObjectName("speed")
        gl.addWidget(QLabel("속도"), 0, 0)
        gl.addWidget(self.sl_speed, 0, 1)
        gl.addWidget(self.lbl_speed, 0, 2)
        self.btn_home = QPushButton("홈")
        self.btn_gopen = QPushButton("그리퍼 열기")
        self.btn_gclose = QPushButton("닫기")
        self.btn_home.setToolTip("홈 위치로 이동 (대기·정지·완료 상태에서만)")
        self.btn_home.clicked.connect(lambda: self.cmd("control", "INFO", "수동: 홈 복귀", command="home"))
        self.btn_gopen.clicked.connect(lambda: self.cmd("control", "INFO", "수동: 그리퍼 열기", command="gripper_open"))
        self.btn_gclose.clicked.connect(lambda: self.cmd("control", "INFO", "수동: 그리퍼 닫기", command="gripper_close"))
        gl.addWidget(self.btn_home, 1, 0)
        gl.addWidget(self.btn_gopen, 1, 1)
        gl.addWidget(self.btn_gclose, 1, 2)
        self.btn_stock = QPushButton("재고 측정")
        self.btn_stock.setToolTip("로봇이 적재대 기둥을 차례로 눌러 블록 개수를 셉니다 (대기·정지·완료 상태에서만)")
        self.btn_stock.clicked.connect(self.request_stock)
        gl.addWidget(self.btn_stock, 2, 0, 1, 3)
        v.addWidget(g4)
        v.addStretch(1)
        for w in (g, g2, g3, g4):
            w.setFixedWidth(250)
        return v

    def build_center(self):
        self.tabs = QTabWidget()
        self.tabs.setFont(QFont(FONT, 11))

        # ① 적재대
        w = QWidget(); l = QVBoxLayout(w)
        self.stock_view = StockView()
        l.addWidget(self.stock_view, 1)
        self.lbl_stock = QLabel("-"); self.lbl_stock.setFont(QFont(FONT, 12, QFont.Bold))
        l.addWidget(self.lbl_stock)
        self.tabs.addTab(w, "① 적재대")

        # ② 평탄화
        w = QWidget(); l = QVBoxLayout(w)
        self.flat_view = FlatView()
        l.addWidget(self.flat_view, 1)
        self.tabs.addTab(w, "② 평탄화")

        # ③ 설치
        w = QWidget(); l = QVBoxLayout(w)
        self.place_view = GridView("시공 계획을 적용하세요")
        l.addWidget(self.place_view, 1)
        l.addWidget(self.legend([(CELL_COLOR[k], t) for k, t in [
            (P.CELL_WAIT, "대기"), (P.CELL_DOING, "작업 중"), (P.CELL_DONE, "완료"),
            (P.CELL_FAIL, "실패"), (P.CELL_SKIP, "건너뜀")]]))
        self.progress = QProgressBar(); self.progress.setFormat("%v / %m 칸  (%p%)")
        l.addWidget(self.progress)
        self.lbl_place = QLabel("-")
        l.addWidget(self.lbl_place)
        self.tabs.addTab(w, "③ 설치")

        # ④ 단차
        w = QWidget(); l = QVBoxLayout(w)
        self.insp_view = GridView("설치 후 검사합니다")
        l.addWidget(self.insp_view, 1)
        l.addWidget(self.legend([(GRAY, "미검사"), (GREEN, "합격"), (RED, "불합격"), (ACCEPT_C, "통과(작업자)"),
                                 (MEASFAIL_C, "측정 실패"), (DARK, "미설치")]))
        self.lbl_insp = QLabel("-"); self.lbl_insp.setFont(QFont(FONT, 12, QFont.Bold))
        l.addWidget(self.lbl_insp)
        self.tabs.addTab(w, "④ 단차 검사")
        return self.tabs

    def build_right(self):
        v = QVBoxLayout()
        g3 = QGroupBox("알람")                       # 가장 중요하므로 맨 위
        self.alarm_box = QVBoxLayout(g3)
        self.lbl_alarm = QLabel("알람 없음")
        self.lbl_alarm.setWordWrap(True)
        self.lbl_alarm.setAlignment(Qt.AlignLeft | Qt.AlignTop)
        self.lbl_alarm.setFixedHeight(104)
        self.lbl_alarm.setFont(QFont(FONT, 9))
        self.alarm_box.addWidget(self.lbl_alarm)
        self.alarm_btns = QHBoxLayout()
        self.alarm_box.addLayout(self.alarm_btns)
        g3.setMinimumHeight(170)
        v.addWidget(g3)

        g = QGroupBox("로봇 상태")
        f = QFormLayout(g)
        self.lbl_robot, self.lbl_action, self.lbl_height = QLabel("-"), QLabel("-"), QLabel("-")
        self.lbl_action.setWordWrap(True)
        self.lbl_joint = QLabel("-"); self.lbl_joint.setFont(QFont("Monospace", 9))
        f.addRow("로봇", self.lbl_robot)
        f.addRow("현재 동작", self.lbl_action)
        f.addRow("툴 높이", self.lbl_height)
        f.addRow("관절 (°)", self.lbl_joint)
        self.lbl_grip = QLabel("-")
        f.addRow("그리퍼·속도", self.lbl_grip)
        v.addWidget(g)

        g2 = QGroupBox("힘 (눌러서 재는 중)")
        l2 = QVBoxLayout(g2)
        self.graph = ForceGraph()
        l2.addWidget(self.graph)
        self.lbl_force = QLabel("-")
        l2.addWidget(self.lbl_force)
        v.addWidget(g2)

        g4 = QGroupBox("안전 감시 (두산 충돌 판정 전에 먼저 정지)")
        gl = QGridLayout(g4)
        self.chk_guard = QCheckBox("감시")
        self.chk_guard.setChecked(True)
        self.chk_guard.toggled.connect(self.guard_enable)
        self.sp_gforce = self.dspin(5, 300, self.node.guard.force_stop, " N")
        self.sp_gtorque = self.dspin(1, 200, self.node.guard.torque_stop, " Nm")
        self.sp_gforce.valueChanged.connect(lambda x: setattr(self.node.guard, "force_stop", x))
        self.sp_gtorque.valueChanged.connect(lambda x: setattr(self.node.guard, "torque_stop", x))
        self.lbl_guard = QLabel("-")
        self.lbl_gval = QLabel("-")
        self.lbl_gval.setFont(QFont("Monospace", 9))
        self.btn_rearm = QPushButton("재무장")
        self.btn_rearm.clicked.connect(self.guard_rearm)
        self.btn_safe_reset = QPushButton("안전 정지 해제")
        self.btn_safe_reset.clicked.connect(self.guard_safe_reset)
        gl.addWidget(self.chk_guard, 0, 0)
        gl.addWidget(self.lbl_guard, 0, 1, 1, 3)
        gl.addWidget(QLabel("툴 힘 정지"), 1, 0)
        gl.addWidget(self.sp_gforce, 1, 1)
        gl.addWidget(QLabel("외력 정지"), 1, 2)
        gl.addWidget(self.sp_gtorque, 1, 3)
        gl.addWidget(self.lbl_gval, 2, 0, 1, 4)
        gl.addWidget(self.btn_rearm, 3, 0, 1, 2)
        gl.addWidget(self.btn_safe_reset, 3, 2, 1, 2)
        v.addWidget(g4)

        v.addStretch(1)
        for w in (g, g2, g3, g4):
            w.setFixedWidth(340)
        return v

    def build_log(self):
        g = QGroupBox("로그")
        v = QVBoxLayout(g)
        h = QHBoxLayout()
        h.addWidget(QLabel("표시"))
        self.cb_level = QComboBox()
        self.cb_level.addItems(["전체", "WARN 이상", "ERROR만"])
        self.cb_level.currentIndexChanged.connect(self.redraw_log)
        h.addWidget(self.cb_level)
        h.addStretch(1)
        v.addLayout(h)
        self.txt_log = QTextEdit()
        self.txt_log.setReadOnly(True)
        self.txt_log.setFixedHeight(96)
        v.addWidget(self.txt_log)
        self.logs = []
        return g

    # 작은 도우미
    def spin(self, lo, hi, val):
        s = QSpinBox(); s.setRange(lo, hi); s.setValue(val)
        return s

    def dspin(self, lo, hi, val, suffix, step=1.0):
        s = QDoubleSpinBox(); s.setRange(lo, hi); s.setValue(val); s.setSuffix(suffix); s.setSingleStep(step)
        return s

    def legend(self, items):
        w = QWidget(); h = QHBoxLayout(w); h.setContentsMargins(0, 0, 0, 0)
        for color, text in items:
            l = QLabel(f"  {text}  ")
            l.setStyleSheet(f"background: {color}; border-radius: 4px;")
            h.addWidget(l)
        h.addStretch(1)
        return w

    def big_button(self, text, color, slot):
        b = QPushButton(text)
        b.setMinimumHeight(40)
        b.setFont(QFont(FONT, 13, QFont.Bold))
        b.setStyleSheet(f"QPushButton {{ background: {color}; color: white; border-radius: 8px; }}"
                        "QPushButton:disabled { background: #d5d8dc; color: #909497; }")
        b.clicked.connect(slot)
        return b

    # ---------------------------------------------------------------- 동작
    def request_stock(self):
        s = self.node.status
        need = s["stock"]["need"] if s and s.get("plan") else 0
        self.node.request_stock(need)
        self.tabs.setCurrentIndex(0)
        self.log("INFO", "[사용자] 재고 측정 요청" + (f" (필요 {need}개)" if need else ""))

    def stock_alive(self):
        return time.time() - self.node.stock_time < P.STOCK_LINK_TIMEOUT

    def cmd(self, cmd, level, text, **kw):
        g = self.node.guard
        if cmd == "action" and kw.get("name") != "stop" and g.is_fault():
            self.log("WARN", "로봇이 안전 정지 상태입니다. 먼저 [안전 정지 해제]를 하세요")
            if getattr(self, "cur_alarm", None):
                self.popup_alarm(self.cur_alarm)
            return
        if cmd in ("action", "start", "resume") and g.tripped:
            g.rearm()                                       # 사용자가 처리했으면 감시 다시 켜기
            self.log("INFO", "안전 감시 재무장")
        self.node.send(cmd, **kw)
        self.log(level, f"[사용자] {text}")

    def plan_values(self):
        return dict(area=self.cb_area.currentData(), rows=self.sp_rows.value(), cols=self.sp_cols.value(),
                    pattern=self.cb_pattern.currentData(), passes=self.sp_passes.value(),
                    flat_force=self.sp_force.value(), tol=self.sp_tol.value())

    def update_need(self, *_):
        kw = self.plan_values()
        n = P.plan_cells(kw)
        why = P.check_plan(kw)
        self.lbl_need.setText(f"= {n}개" + (f" ⚠최대{P.MAX_CELLS}" if why else ""))
        self.lbl_need.setToolTip(why or "필요 블록 수")
        self.lbl_need.setStyleSheet("color: #c0392b; font-weight: bold;" if why else "font-weight: bold;")

    def apply_plan(self):
        kw = self.plan_values()
        self.cmd("plan", "INFO", f"계획 적용: {P.AREAS[kw['area']]} {kw['rows']}x{kw['cols']} "
                 f"({P.plan_cells(kw)}칸) {P.PATTERNS[kw['pattern']]}, "
                 f"평탄화 {kw['passes']}회 {kw['flat_force']:.0f}N, 단차 ±{kw['tol']:.1f}mm", **kw)

    def send_speed(self):
        v = self.sl_speed.value()
        self.cmd("control", "INFO", f"속도 {v}%", command="set_speed", value=float(v))

    def log(self, level, text):
        self.logs.append((level, time.strftime("%H:%M:%S"), text))
        self.redraw_log()

    def redraw_log(self):
        allowed = [("INFO", "WARN", "ERROR"), ("WARN", "ERROR"), ("ERROR",)][self.cb_level.currentIndex()]
        color = {"INFO": "#17202a", "WARN": "#b9770e", "ERROR": "#c0392b"}
        html = [f'<span style="color:{color[l]}">{t} [{l}] {m}</span>'
                for l, t, m in self.logs[-300:] if l in allowed]
        self.txt_log.setHtml("<br>".join(html))
        self.txt_log.verticalScrollBar().setValue(self.txt_log.verticalScrollBar().maximum())

    def changed(self, key, value):
        if self.last.get(key) != value:
            self.last[key] = value
            return True
        return False

    # ---------------------------------------------------------------- 갱신
    def refresh(self):
        now = time.time()
        task_ok = now - self.node.status_time < LINK_TIMEOUT
        robot_ok = now - self.node.joint_time < LINK_TIMEOUT
        self.led_task.set(task_ok)
        self.led_robot.set(robot_ok)
        self.lbl_joint.setText(" ".join(f"{d:6.1f}" for d in self.node.joint_deg)
                               if self.node.joint_deg and robot_ok else "수신 없음")

        s = self.node.status if task_ok else None
        self.update_buttons(s)
        self.update_stock(s)                 # 재고 측정 노드 결과는 작업 노드 없이도 보여 줌
        if not s:
            self.lbl_state.setText("작업 노드 연결 없음")
            self.lbl_state.setStyleSheet("color: white; background: #7f8c8d; border-radius: 8px; padding: 6px;")
            if self.changed("link", False) and "state" in self.last:
                self.log("ERROR", "작업 노드와 연결이 끊겼습니다")
                self.close_popup("alarm")
                self.popup("link", QMessageBox.Warning, "통신 끊김",
                           "작업 노드와 연결이 끊겼습니다.\n작업 노드가 켜져 있는지, 같은 네트워크 설정인지 확인하세요.")
            return
        if self.changed("link", True):
            self.close_popup("link")

        state = s["state"]
        self.lbl_state.setText(P.STATE_TEXT.get(state, state))
        fg = "#17202a" if state == P.IDLE else "white"
        self.lbl_state.setStyleSheet(f"color: {fg}; background: {STATE_COLOR.get(state, '#7f8c8d')};"
                                     " border-radius: 8px; padding: 6px;")
        ce = s.get("config_error")
        if self.changed("config_error", ce) and ce:
            self.log("ERROR", f"[E13 CONFIG_INVALID] {ce}")
            self.popup("config", QMessageBox.Critical, "설정 파일 오류 (E13)",
                       f"<b>작업 노드 설정 파일 오류</b><br>{ce}<br><br>"
                       "계획 적용·기준 측정·시작을 받지 않습니다.<br>파일을 고친 뒤 작업 노드를 다시 실행하세요.")
        elif not ce:
            self.close_popup("config")
        pr = s.get("plan_result")
        if pr and self.changed("plan_result", json.dumps(pr, sort_keys=True)):
            if pr["accepted"]:
                self.log("INFO", pr["msg"])
            else:
                self.log("ERROR", pr["msg"])
                self.popup("plan", QMessageBox.Warning, "계획 오류",
                           f"<b>계획을 적용하지 않았습니다</b><br>{pr['msg']}<br><br>값을 고친 뒤 다시 [계획 적용]을 누르세요.")
        if self.changed("state", state):
            self.log("ERROR" if state == P.ESTOP else "INFO", f"상태: {P.STATE_TEXT.get(state, state)}")
            if state == P.DONE:
                self.popup_done(s)
        if self.changed("action", s["action"]) and s["action"]:
            self.log("WARN" if s["action"].startswith("[E") else "INFO", s["action"])

        self.update_stages(s)
        self.update_calib(s["calib"])
        self.update_flat(s)
        self.update_place(s)
        self.update_inspect(s)
        self.update_robot(s)
        self.update_alarm(s["alarm"])

    def update_stages(self, s):
        for i, l in enumerate(self.stage_lbls[:4]):
            bg, fg = STAGE_STYLE[s["stage_st"][i]]
            l.setStyleSheet(f"background: {bg}; color: {fg}; border-radius: 8px;")
        done = s["state"] == P.DONE
        bg, fg = STAGE_STYLE[P.S_DONE if done else P.S_WAIT]
        self.stage_lbls[4].setStyleSheet(f"background: {'#1e8449' if done else bg}; "
                                         f"color: {'white' if done else fg}; border-radius: 8px;")
        if self.changed("stage", s["stage"]) and s["stage"] >= 0:
            self.tabs.setCurrentIndex(s["stage"])          # 진행 중인 단계 탭으로 자동 전환
            self.log("INFO", f"단계 시작: {P.STAGES[s['stage']]}")

    def update_calib(self, c):
        if c:
            self.lbl_floor.setText(f"{c['floor_z']:.2f} mm")
            self.lbl_thick.setText(f"{c['block_t']:.2f} mm")
        else:
            self.lbl_floor.setText("미측정")
            self.lbl_thick.setText("미측정")

    def stock_measured_view(self, s):
        """재고 측정 노드 결과가 있으면 그것을 적재대 그림 형식으로 바꿔 준다 (없으면 None)."""
        m = self.node.stock_meas
        if not m or (m.get("seq", 0) == 0 and m.get("state") != "measuring"):
            return None
        need = s["stock"]["need"] if s and s.get("plan") else m.get("need", 0)
        cur = m.get("current", -1)
        if self.changed("stock_seq_state", (m.get("seq"), m.get("state"))):
            if m.get("state") == "measuring":
                self.log("INFO", "재고 측정 중")
            elif m.get("state") == "done":
                txt = " · ".join(f"{i + 1}번 {'실패' if f else f'{c}개'}"
                                 for i, (c, f) in enumerate(zip(m["counts"], m["failed"])))
                bad = any(m["failed"]) or (need and m["total"] < need)
                self.log("WARN" if bad else "INFO", f"재고 측정 결과: {txt} · 합계 {m['total']}개"
                         + (f" / 필요 {need}개" if need else ""))
                for i, r in enumerate(m.get("reasons") or []):
                    if m["failed"][i] and r:
                        self.log("WARN", f"기둥 {i + 1} 측정 실패: {r}")
        if self.changed("stock_cur", (m.get("seq"), cur)) and cur >= 0:
            self.log("INFO", f"기둥 {cur + 1} 측정 중")
        return {"rows": m.get("rows", 2), "cols": m.get("cols", 2), "counts": m["counts"], "heights": m["heights"],
                "failed": m["failed"], "current": cur, "need": need, "max_stack": m.get("max_stack", 3),
                "next": None, "measuring": m.get("state") == "measuring", "source": "재고 측정"}

    def update_stock(self, s):
        st = self.stock_measured_view(s) or (s["stock"] if s else None)
        if st is None:
            self.stock_view.set_data([], -1, 3)
            self.lbl_stock.setText("작업 노드·재고 측정 노드 없음")
            self.lbl_stock.setStyleSheet("color: #7f8c8d;")
            return
        failed = st.get("failed") or [False] * len(st["counts"])
        self.stock_view.set_data(list(zip(st["counts"], st["heights"], failed)), st["current"],
                                 st.get("max_stack", 3), st.get("next"))
        measured = [c for c in st["counts"] if c is not None]
        have = sum(measured)
        if measured:
            short = have < st["need"]
            nf = sum(1 for x in failed if x)
            src = f"[{st['source']}] " if st.get("source") else ""
            if st.get("need"):
                head = f"{src}적재대 블록 {have}개 / 필요 {st['need']}개" + ("  ⚠ 부족" if short else "")
            else:
                head = f"{src}적재대 블록 {have}개"
                short = False
            self.lbl_stock.setText(head + (f"  (측정 실패 {nf}개 기둥은 세지 않음)" if nf else "")
                                   + ("  · 측정 중…" if st.get("measuring") else ""))
            self.lbl_stock.setStyleSheet("color: #c0392b;" if short else "color: #1e8449;")
        elif st.get("measuring"):
            self.lbl_stock.setText(f"[{st.get('source', '측정')}] 측정 중…")
            self.lbl_stock.setStyleSheet("color: #1b4f72;")
        else:
            self.lbl_stock.setText(f"필요 블록 {st['need']}개 (측정 전)")
            self.lbl_stock.setStyleSheet("")

    def update_flat(self, s):
        f, plan = s["flat"], s["plan"]
        ratio = plan["rows"] / plan["cols"] * 0.6 if plan else 0.75
        self.flat_view.set_data(f["passes"], f["pass_done"], f["progress"], f["tool"], ratio)

    def update_place(self, s):
        plan, pl = s["plan"], s["place"]
        if not plan:
            self.place_view.set_data(0, 0, [])
            self.insp_view.set_data(0, 0, [])
            return
        rows, cols = plan["rows"], plan["cols"]
        areas = [P.AREAS[a] for a in P.plan_areas(plan)]
        no = {idx: n + 1 for n, idx in enumerate(P.plan_order(plan))}
        cells = [(CELL_COLOR[c], str(no[i])) for i, c in enumerate(pl["cells"])]
        self.place_view.set_data(rows, cols, cells, pl["current"], plan["pattern"] == "running", areas)
        self.progress.setMaximum(max(P.plan_cells(plan), 1))
        self.progress.setValue(s["ok"] + s["skip"])
        cur = f"{no[pl['current']]}번 칸 · {pl['phase']}" if pl["current"] in no else "-"
        self.lbl_place.setText(f"현재: {cur}     완료 {s['ok']}   실패 {s['fail']}   건너뜀 {s['skip']}")

    def update_inspect(self, s):
        plan, ins = s["plan"], s["inspect"]
        if not plan:
            return
        rows, cols, tol = plan["rows"], plan["cols"], plan["tol"]
        cells = []
        for i, (dz, j) in enumerate(zip(ins["dz"], ins["judge"])):
            if j == P.J_NOT_INST or (j == P.J_NONE and s["place"]["cells"][i] == P.CELL_SKIP):
                cells.append((DARK, "미설치"))
            elif j == P.J_MEAS_FAIL:
                cells.append((MEASFAIL_C, "측정 실패"))
            elif j == P.J_ACCEPT:
                cells.append((ACCEPT_C, f"통과\n{dz:+.2f}" if dz is not None else "통과"))
            else:
                cells.append((JUDGE_COLOR[j], "-" if dz is None else f"{dz:+.2f}"))
        self.insp_view.set_data(rows, cols, cells, ins["current"], plan["pattern"] == "running",
                                [P.AREAS[a] for a in P.plan_areas(plan)])
        vals = [abs(d) for d in ins["dz"] if d is not None]
        judged = [j for j in ins["judge"] if j != P.J_NONE]
        if vals or judged:
            cnt = {k: sum(1 for j in judged if j == k) for k in P.JUDGE_TEXT}
            self.lbl_insp.setText(f"합격 {cnt[P.J_PASS]} · 통과(작업자) {cnt[P.J_ACCEPT]} · 측정 실패 {cnt[P.J_MEAS_FAIL]}"
                                  f" · 미설치 {cnt[P.J_NOT_INST]}"
                                  + (f" · 최대 단차 {max(vals):.2f} mm (허용 ±{tol:.1f})" if vals else ""))
        else:
            self.lbl_insp.setText(f"단차 허용 ±{tol:.1f} mm (설치한 블록 윗면을 눌러 높이 측정)")

    def update_robot(self, s):
        self.lbl_robot.setText(s["robot_state"])
        self.lbl_action.setText(s["action"] or "-")
        self.lbl_height.setText(f"바닥 위 {s['height']:.1f} mm")
        g, sp = s.get("gripper_closed"), s.get("speed_pct")
        self.lbl_grip.setText(("-" if g is None else ("닫힘 (잡음)" if g else "열림"))
                              + ("" if sp is None else f"   ·   속도 {sp:.0f} %"))
        if sp is not None and not self.sl_speed.isSliderDown() and self.changed("speed_pct", sp):
            self.sl_speed.blockSignals(True)
            self.sl_speed.setValue(int(sp))
            self.lbl_speed.setText(f"{int(sp)} %")
            self.sl_speed.blockSignals(False)
        f, lim = s["force"], s["force_limit"]
        warn = s.get("force_warn") or lim * P.FORCE_WARN_RATIO
        self.lbl_force.setText(f"현재 {f:.1f} N  /  경고 {warn:.0f} N  /  정지 {lim:.0f} N")
        self.lbl_force.setStyleSheet("color: #b9770e; font-weight: bold;" if warn <= f < lim
                                     else "color: #c0392b; font-weight: bold;" if f >= lim else "")
        if self.changed("force_warn_on", f >= warn) and f >= warn:
            self.log("WARN", f"힘 경고: {f:.1f} N (경고선 {warn:.0f} N, 정지선 {lim:.0f} N)")
        self.graph.add(f, lim, warn)

    def update_alarm(self, alarm):
        self.cur_alarm = alarm
        key = json.dumps(alarm, sort_keys=True) if alarm else None
        if key == self.alarm_key:
            return
        self.alarm_key = key
        while self.alarm_btns.count():                    # 선택 버튼 다시 만들기
            w = self.alarm_btns.takeAt(0).widget()
            if w:
                w.deleteLater()
        if not alarm:
            self.lbl_alarm.setText("알람 없음")
            self.lbl_alarm.setStyleSheet("color: #1e8449; padding: 6px;")
            self.close_popup("alarm")                      # 처리되면 팝업 자동 닫기
            return
        self.popup_alarm(alarm)
        self.lbl_alarm.setText(alarm_title(alarm) + "\n" + alarm["msg"])
        self.lbl_alarm.setStyleSheet("background: #fadbd8; color: #922b21; padding: 6px; border-radius: 6px;")
        self.log("ERROR", f"알람 {alarm_title(alarm)} {alarm['msg']}")
        for name in alarm.get("actions", []):
            b = QPushButton(P.ACTIONS.get(name, name))
            b.setObjectName(f"act_{name}")
            b.setMinimumHeight(40)
            b.setFont(QFont(FONT, 11, QFont.Bold))
            b.setStyleSheet("QPushButton { background: #fdebd0; border: 1px solid #e67e22; border-radius: 6px; }")
            b.clicked.connect(lambda _, n=name: self.cmd("action", "WARN", f"알람 처리: {P.ACTIONS.get(n, n)}", name=n))
            self.alarm_btns.addWidget(b)

    # ---------------------------------------------------------------- 안전 감시
    def dsr_tick(self):
        """두산 컨트롤러 오류(E08)와 연결 끊김(E09). 운전 중이면 작업 노드가 알람으로 멈춘다."""
        while self.node.dsr_events:
            kind, m = self.node.dsr_events.pop(0)
            if kind == "error":
                level = DSR_LEVEL.get(m.level, "ERROR")
                detail = " / ".join(x for x in (m.msg1, m.msg2, m.msg3) if x)
                text = f"{DSR_GROUP.get(m.group, m.group)} 코드 {m.code}" + (f": {detail}" if detail else "")
                self.log(level, f"[E08 두산 {level}] {text}")
                if m.level < 3:
                    continue
                self.node.send("robot_error", msg=text)
                if "fault" not in self.popups:
                    self.popup("dsr_error", QMessageBox.Critical, "두산 로봇 오류 (E08)",
                               f"<b>두산 컨트롤러 오류</b><br>{text}<br><br>"
                               "TP 화면에서 오류 내용을 확인하고 원인을 없앤 뒤 진행하세요.")
            else:
                self.log("ERROR", "[E09] 로봇 연결이 끊겼습니다 (두산 컨트롤러)")
                self.node.send("robot_disconnected", msg="컨트롤러 연결 끊김")
                self.popup("dsr_link", QMessageBox.Critical, "로봇 연결 끊김 (E09)",
                           "<b>로봇 컨트롤러와 연결이 끊겼습니다</b><br>"
                           "이더넷 케이블과 컨트롤러 전원을 확인하고 bringup 을 다시 실행하세요.<br>"
                           "다시 연결되기 전에는 [재시도]하지 마세요.")

    def guard_tick(self):
        self.dsr_tick()
        g = self.node.guard
        g.poll()
        while g.events:
            kind, info = g.events.pop(0)
            if kind == "trip":
                text = (f"{info['reason']} {info['value']:.1f} {info['unit']} > 정지 {info['limit']:.0f} {info['unit']}")
                self.log("ERROR", f"[사전 정지] {text}" + ("" if info["sent"] else " (정지 서비스 없음!)"))
                self.node.send("guard_stop", msg=text)      # 작업 노드: 하던 일을 멈추고 알람
                if not (self.node.status and self.node.status.get("state") in (P.RUNNING, P.CALIB)):
                    self.popup("guard", QMessageBox.Warning, "사전 정지",
                               f"<b>사전 정지</b><br>{text}<br><br>두산 충돌 판정 전에 UI 가 로봇을 멈췄습니다."
                               "<br>원인을 확인한 뒤 [재무장]하세요.",
                               [("재무장", self.guard_rearm), ("닫기", None)])
            elif kind == "fault":
                self.log("ERROR", f"[두산 안전 정지] 로봇 상태 {info}")
                self.node.send("robot_fault", msg=f"로봇 상태 {info}")
                self.popup("fault", QMessageBox.Critical, "두산 안전 정지",
                           f"<b>로봇이 안전 정지했습니다 ({info})</b><br>두산 컨트롤러가 멈춘 상태입니다."
                           "<br>원인(충돌·걸림)을 없앤 뒤 [안전 정지 해제]를 누르세요.",
                           [("안전 정지 해제", self.guard_safe_reset), ("닫기", None)])
            elif kind == "fault_clear":
                self.log("INFO", f"두산 안전 정지 해제됨 → {info}")
                self.close_popup("fault")
                if getattr(self, "cur_alarm", None):
                    self.popup_alarm(self.cur_alarm)         # 이제 재시도/정지 선택
        ok = g.available and g.connected()
        if self.changed("force_stale", g.force_stale()) and g.force_stale():
            self.log("WARN", "힘/외력 값이 늦게 들어옵니다 (동기 이동 중?). 이동 중 힘 감시가 안 됩니다")
        if not g.available:
            txt, css = "두산 패키지 없음", "color: #7f8c8d;"
        elif not g.enabled:
            txt, css = "감시 꺼짐", "color: #b9770e; font-weight: bold;"
        elif g.is_fault():
            txt, css = f"두산 안전 정지 ({g.state_text()})", "color: white; background: #c0392b; padding: 2px;"
        elif g.tripped:
            txt, css = "사전 정지함 (재무장 필요)", "color: white; background: #e67e22; padding: 2px;"
        elif g.force_stale():
            txt, css = "힘 값 지연: 이동 중 힘 감시 안 됨", "color: white; background: #d4ac0d; padding: 2px;"
        elif ok:
            txt, css = f"감시 중 · {g.state_text()}", "color: #1e8449; font-weight: bold;"
        else:
            txt, css = "로봇 응답 없음", "color: #7f8c8d;"
        self.lbl_guard.setText(txt)
        self.lbl_guard.setStyleSheet(css)
        lines = [f"툴 힘 {g.force:5.1f} N   최대 외력 J{g.torque_joint + 1} {g.torque:5.1f} Nm"
                 if ok and g.force is not None and g.torque is not None else "툴 힘 / 외력: 값 없음"]
        am, vm = g.angle_margin(), g.vel_max()
        if am and vm and self.node.joint_time > time.time() - LINK_TIMEOUT:
            lines.append(f"각도 여유 J{am[0] + 1} {am[1]:5.1f}°   속도 J{vm[0] + 1} {vm[1]:5.1f}/{vm[2]:.0f} °/s")
        else:
            lines.append("관절 각도 / 속도: 값 없음")
        self.lbl_gval.setText("\n".join(lines))
        self.lbl_gval.setStyleSheet("color: #b9770e;" if am and am[1] < 0 else "")
        self.btn_rearm.setEnabled(bool(g.tripped))
        self.btn_safe_reset.setEnabled(g.is_fault())

    def guard_enable(self, on):
        self.node.guard.enabled = on
        self.log("WARN" if not on else "INFO", "안전 감시 " + ("켬" if on else "끔"))

    def guard_rearm(self):
        self.node.guard.rearm()
        self.close_popup("guard")
        self.log("INFO", "[사용자] 안전 감시 재무장")

    def guard_safe_reset(self):
        if self.node.guard.safe_reset():
            self.log("WARN", "[사용자] 두산 안전 정지 해제 요청")
        else:
            self.log("WARN", "안전 정지 해제 불가 (안전 정지 상태가 아니거나 서비스 없음)")

    # ---------------------------------------------------------------- 팝업
    def popup(self, kind, icon, title, text, buttons=(("확인", None),)):
        """화면을 막지 않는 팝업 (항상 위). buttons = [(글자, 누르면 실행할 함수 또는 None)]"""
        self.close_popup(kind)
        box = QMessageBox(self)
        box.setWindowModality(Qt.NonModal)
        box.setWindowFlags(box.windowFlags() | Qt.WindowStaysOnTopHint)
        box.setIcon(icon)
        box.setWindowTitle(title)
        box.setText(text)
        box.setFont(QFont(FONT, 12))
        box.setStyleSheet("QPushButton { min-width: 110px; min-height: 36px; font-weight: bold; }")
        actions = {}
        for label, fn in buttons:
            b = box.addButton(label, QMessageBox.AcceptRole)
            b.setObjectName(f"pop_{kind}_{label}")
            actions[b] = fn
        box.buttonClicked.connect(lambda b: actions.get(b) and actions[b]())
        box.finished.connect(lambda _: self.popups.get(kind) is box and self.popups.pop(kind))
        self.popups[kind] = box
        box.show()
        return box

    def close_popup(self, kind):
        box = self.popups.pop(kind, None)
        if box:
            box.close()

    def popup_alarm(self, alarm):
        if alarm["code"] == "ROBOT_FAULT" and self.node.guard.is_fault():
            return              # 먼저 [안전 정지 해제] 팝업. 해제되면 이 알람 팝업을 띄운다
        if alarm["code"] == "E-STOP":
            self.popup("alarm", QMessageBox.Critical, "비상정지",
                       f"<b>비상정지</b><br>{alarm['msg']}",
                       [("비상정지 해제", lambda: self.cmd("reset", "WARN", "비상정지 해제")), ("닫기", None)])
            return
        btns = [(P.ACTIONS.get(n, n), (lambda n=n: self.cmd("action", "WARN", f"알람 처리: {P.ACTIONS.get(n, n)}", name=n)))
                for n in alarm.get("actions", [])]
        self.popup("alarm", QMessageBox.Critical, f"알람 {alarm['code']}",
                   f"<b>{alarm_title(alarm)}</b><br>{alarm['msg']}<br><br>처리 방법을 선택하세요. "
                   "고를 때까지 다음 동작은 하지 않습니다.", btns or [("확인", None)])

    def popup_done(self, s):
        dz = [abs(d) for d in s["inspect"]["dz"] if d is not None]
        judge = s["inspect"]["judge"]
        cnt = {k: sum(1 for j in judge if j == k) for k in P.JUDGE_TEXT}
        text = (f"<b>시공 완료</b><br><br>설치 {s['ok']}개 · 건너뜀 {s['skip']}개 · 실패 시도 {s['fail']}회<br>"
                f"단차: 합격 {cnt[P.J_PASS]} · 통과(작업자) {cnt[P.J_ACCEPT]} · 측정 실패 {cnt[P.J_MEAS_FAIL]}"
                f" · 미설치 {cnt[P.J_NOT_INST]}"
                + (f"<br>최대 단차 {max(dz):.2f} mm" if dz else "")
                + "<br><br>결과는 웹 대시보드에서 CSV 로 받을 수 있습니다")
        self.popup("done", QMessageBox.Information, "시공 완료", text)

    def update_buttons(self, s):
        state = s["state"] if s else None
        ready = bool(s and s["plan"] and s["calib"])
        idle_like = state in (P.IDLE, P.READY, P.STOPPED, P.DONE)
        en = {
            self.btn_plan: idle_like,
            self.btn_calib: idle_like,
            self.btn_start: state in (P.READY, P.STOPPED) and ready,
            self.btn_pause: state == P.RUNNING,
            self.btn_resume: state == P.PAUSED,
            self.btn_stop: state in (P.RUNNING, P.PAUSED, P.ALARM, P.CALIB),
            self.btn_reset: state == P.ESTOP,
            self.btn_home: state in P.MANUAL_STATES,
            self.btn_gopen: state in P.MANUAL_STATES,
            self.btn_gclose: state in P.MANUAL_STATES,
            self.btn_stock: self.stock_alive() and (self.node.stock_meas or {}).get("state") != "measuring"
                            and (s is None or state in P.MANUAL_STATES),
            self.sl_speed: bool(s) and state != P.ESTOP,
        }
        if s and s.get("config_error"):                  # E13: 계획·보정·시작 잠금
            for b in (self.btn_plan, self.btn_calib, self.btn_start):
                en[b] = False
        for b, e in en.items():
            b.setEnabled(e)
        if not s:
            hint = "작업 노드를 기다리는 중"
        elif s.get("config_error"):
            hint = "[E13] 설정 파일 오류: 파일을 고친 뒤 작업 노드를 다시 실행하세요"
        elif not s["plan"]:
            hint = "① 시공 계획을 적용하세요"
        elif not s["calib"]:
            hint = "② [기준 측정]을 먼저 하세요"
        else:
            hint = P.STATE_HINT.get(state, "")
            rp = s.get("resume")
            if state == P.STOPPED and rp:
                hint += f"\n→ 이어서: {P.STAGES[rp['stage']]}" + (f" {rp['cell']}번 칸부터" if rp.get("cell") else "")
        self.lbl_hint.setText(hint)

    def find_action_button(self, name):
        return self.findChild(QPushButton, f"act_{name}")


def main(args=None):
    rclpy.init(args=args)
    node = HmiNode()
    app = QApplication(sys.argv)
    signal.signal(signal.SIGINT, lambda *_: app.quit())    # 터미널 Ctrl+C 로 종료
    win = MainWindow(node)
    win.show()

    spin = QTimer()
    spin.timeout.connect(lambda: rclpy.spin_once(node, timeout_sec=0.0))
    spin.start(10)

    code = app.exec_()
    spin.stop()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
