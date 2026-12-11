"""사전 차단 감시 (UI 안에서 실행).

두산 컨트롤러의 충돌 판정 / 안전 정지 / 복구 모드가 걸리기 전에, 우리가 정한 더 낮은 임계에서 먼저 멈춘다.

  20 Hz 로 읽는 값 (두산 ROS 서비스, /dsr01/dsr_controller2/...)
    aux_control/get_tool_force       툴 끝 힘 [N]          → 크기 √(Fx²+Fy²+Fz²)
    aux_control/get_external_torque  관절별 외력 토크 [Nm] → 가장 큰 관절 값
    system/get_robot_state           로봇 상태 (1 STANDBY, 2 MOVING, 5 SAFE_STOP ...)

  /dsr01/joint_states 로 받는 관절 각도 [°] 와 그 변화로 계산한 각속도 [°/s]
    각도: 한계 MARGIN_DEG 전에서, 바깥쪽으로 움직일 때만 정지 (안쪽으로 빼내는 동작은 허용)
    각속도: 한계 MARGIN_VEL 전에서 정지

  임계를 넘으면 motion/move_stop(DR_QSTOP) 을 부르고 '정지함' 으로 잠근다 (재무장 전까지 다시 안 부름).
  로봇이 이미 안전 정지 상태면 알리고, system/set_robot_control 로 해제할 수 있게 한다.

주의: UI 가 꺼지거나 멈추면 감시도 멈춘다. 최종 안전장치는 물리 비상정지와 두산 안전 기능이다.
가상(에뮬레이터)에서는 힘이 항상 0 이라서, 검증할 때는 test_force / test_torque 로 가짜 값을 더한다.
"""

import math
import time

try:
    from dsr_msgs2.srv import GetExternalTorque, GetRobotState, GetToolForce, MoveStop, SetRobotControl
    HAVE_DSR = True
except ImportError:          # 두산 패키지가 없는 PC 에서도 UI 는 뜨게
    HAVE_DSR = False

SRV_PREFIX = "/dsr01/dsr_controller2/"

ROBOT_STATE = {
    0: "INITIALIZING", 1: "STANDBY", 2: "MOVING", 3: "SAFE_OFF", 4: "TEACHING", 5: "SAFE_STOP",
    6: "EMERGENCY_STOP", 7: "HOMING", 8: "RECOVERY", 9: "SAFE_STOP2", 10: "SAFE_OFF2", 15: "NOT_READY",
}
FAULT_STATES = {3, 5, 6, 8, 9, 10}        # 두산이 이미 멈춘 상태
DR_QSTOP = 1                              # 급정지 (서보는 유지)
CONTROL_RESET_SAFE_STOP = 2
CONTROL_RESET_SAFE_OFF = 3

# 실습 로봇 티치 펜던트 Robot Limits (2026-12-11 확인)
#   TCP 힘: 일반 96 N / 감속 48 N, 충돌 민감도 60
#   조인트 각도: J1 ±360, J2 ±95, J3 ±135, J4 ±360, J5 ±135, J6 ±360 [°] (허용치 ±3°)
#   조인트 각속도: J1 150, J2 150, J3 180, J4~J6 225 [°/s] (허용치 10 °/s)
DEFAULT_FORCE_STOP = 40.0                 # [N]  감속 모드 48 N 보다 낮게, 블록 누르기 30 N 보다 높게
DEFAULT_TORQUE_STOP = 20.0                # [Nm] 관절 외력 (몸통이 어딘가에 닿음)
JOINT_ANGLE_LIMIT = [360.0, 95.0, 135.0, 360.0, 135.0, 360.0]   # [°]
JOINT_VEL_LIMIT = [150.0, 150.0, 180.0, 225.0, 225.0, 225.0]    # [°/s]
MARGIN_DEG = 5.0                          # 각도 한계 5° 전에서 정지
MARGIN_VEL = 5.0                          # 각속도 한계 5 °/s 전에서 정지
OUTWARD_VEL = 1.0                         # 이 속도 이상으로 한계 쪽으로 움직이면 '바깥쪽' [°/s]
REARM_GRACE = 0.5                         # 재무장 직후 관절 판정을 쉬는 시간 (급정지 후 밀림) [s]
VEL_WINDOW = 0.05                         # 각속도 계산 간격 [s]


class Guard:
    def __init__(self, node, prefix=SRV_PREFIX):
        self.node = node
        self.available = HAVE_DSR
        self.enabled = True
        self.force_stop = DEFAULT_FORCE_STOP
        self.torque_stop = DEFAULT_TORQUE_STOP
        self.force = self.torque = None
        self.torque_joint = -1
        self.state = None
        self.t_data = 0.0
        self.tripped = None                # {"reason", "value", "limit", "time"}
        self.events = []                   # 메인 창이 꺼내 가는 이벤트 [(종류, 내용)]
        self.joint = None                  # 관절 각도 [°]
        self.jvel = None                   # 관절 각속도 [°/s]
        self._jprev = None                 # (시각, 각도) 각속도 계산용
        self._grace_until = 0.0
        self.angle_stop = [l - MARGIN_DEG for l in JOINT_ANGLE_LIMIT]
        self.vel_stop = [l - MARGIN_VEL for l in JOINT_VEL_LIMIT]
        self.test_force = 0.0              # 가상 검증용 가짜 힘 [N]
        self.test_torque = 0.0
        self._busy = {}
        if not HAVE_DSR:
            return
        c = node.create_client
        self.cli = {
            "force": (c(GetToolForce, prefix + "aux_control/get_tool_force"), lambda: GetToolForce.Request(ref=0)),
            "torque": (c(GetExternalTorque, prefix + "aux_control/get_external_torque"), GetExternalTorque.Request),
            "state": (c(GetRobotState, prefix + "system/get_robot_state"), GetRobotState.Request),
        }
        self.cli_stop = c(MoveStop, prefix + "motion/move_stop")
        self.cli_ctrl = c(SetRobotControl, prefix + "system/set_robot_control")

    # ------------------------------------------------------------------ 읽기
    def connected(self):
        return time.time() - self.t_data < 1.0

    def force_stale(self, limit=0.3):
        """관절 값은 들어오는데 힘/외력 값만 limit 초 넘게 안 들어옴 (동기 이동 중이면 두산이 답을 안 함)."""
        joint_alive = self._jprev is not None and time.time() - self._jprev[0] < 0.5
        return joint_alive and self.t_data > 0 and time.time() - self.t_data > limit

    def state_text(self):
        return ROBOT_STATE.get(self.state, "-") if self.state is not None else "-"

    def is_fault(self):
        return self.state in FAULT_STATES

    def poll(self):
        """주기적으로 부른다. 앞의 요청이 끝난 서비스만 다시 요청 (막히지 않음)."""
        if not self.available:
            return
        for key, (cli, req) in self.cli.items():
            if self._busy.get(key) or not cli.service_is_ready():
                continue
            self._busy[key] = True
            cli.call_async(req()).add_done_callback(lambda f, k=key: self._on_result(k, f))

    def _on_result(self, key, fut):
        self._busy[key] = False
        try:
            r = fut.result()
        except Exception:      # noqa: BLE001  서비스가 죽어도 UI 는 계속
            return
        if r is None or not r.success:
            return
        self.t_data = time.time()
        if key == "force":
            f = r.tool_force
            self.force = math.sqrt(f[0] ** 2 + f[1] ** 2 + f[2] ** 2) + self.test_force
        elif key == "torque":
            t = [abs(x) for x in r.ext_torque]
            self.torque_joint = max(range(6), key=lambda i: t[i])
            self.torque = t[self.torque_joint] + self.test_torque
        else:
            prev, self.state = self.state, r.robot_state
            if self.state in FAULT_STATES and prev not in FAULT_STATES:
                self.events.append(("fault", self.state_text()))
            elif prev in FAULT_STATES and self.state not in FAULT_STATES:
                self.events.append(("fault_clear", self.state_text()))
        self.check()

    def on_joint(self, deg, t=None):
        """관절 각도 [°] 를 받을 때마다 부른다 (HMI 의 joint_states 콜백)."""
        t = time.time() if t is None else t
        if self._jprev is None:
            self._jprev = (t, deg)
        elif t - self._jprev[0] >= VEL_WINDOW:
            dt = t - self._jprev[0]
            self.jvel = [(a - b) / dt for a, b in zip(deg, self._jprev[1])]
            self._jprev = (t, deg)
        self.joint = deg
        self.check_joint()

    def angle_margin(self):
        """(관절 번호, 정지선까지 남은 각도) 중 가장 작은 것."""
        if not self.joint:
            return None
        m = [(i, self.angle_stop[i] - abs(q)) for i, q in enumerate(self.joint)]
        return min(m, key=lambda x: x[1])

    def vel_max(self):
        """(관절 번호, |각속도|, 정지선) 중 정지선 대비 가장 큰 것."""
        if not self.jvel:
            return None
        i = max(range(6), key=lambda k: abs(self.jvel[k]) / self.vel_stop[k])
        return i, abs(self.jvel[i]), self.vel_stop[i]

    def check_joint(self):
        if not self.enabled or self.tripped or self.is_fault() or not self.joint or not self.jvel:
            return
        if time.time() < self._grace_until:
            return
        for i, (q, v) in enumerate(zip(self.joint, self.jvel)):
            if abs(v) > self.vel_stop[i]:
                self.trip(f"J{i + 1} 각속도", abs(v), self.vel_stop[i], "°/s")
                return
            outward = (q > 0 and v > OUTWARD_VEL) or (q < 0 and v < -OUTWARD_VEL)
            if abs(q) > self.angle_stop[i] and outward:
                self.trip(f"J{i + 1} 각도", abs(q), self.angle_stop[i], "°")
                return

    # ------------------------------------------------------------------ 판단
    def check(self):
        if not self.enabled or self.tripped or self.is_fault():
            return
        if self.force is not None and self.force > self.force_stop:
            self.trip("툴 힘", self.force, self.force_stop, "N")
        elif self.torque is not None and self.torque > self.torque_stop:
            self.trip(f"관절 {self.torque_joint + 1} 외력", self.torque, self.torque_stop, "Nm")

    def trip(self, reason, value, limit, unit):
        self.tripped = {"reason": reason, "value": value, "limit": limit, "unit": unit, "time": time.time()}
        sent = False
        if self.available and self.cli_stop.service_is_ready():
            self.cli_stop.call_async(MoveStop.Request(stop_mode=DR_QSTOP))
            sent = True
        self.events.append(("trip", dict(self.tripped, sent=sent)))

    # ------------------------------------------------------------------ 조작
    def rearm(self):
        """정지 잠금을 푼다. 옛 값은 버리고, 새로 읽은 값이 여전히 임계를 넘으면 다시 멈춘다."""
        self.tripped = None
        self.force = self.torque = None
        self._grace_until = time.time() + REARM_GRACE

    def safe_reset(self):
        """두산 안전 정지 / 서보 꺼짐 해제. 원인을 없앤 뒤에만 누르게 한다."""
        if not (self.available and self.cli_ctrl.service_is_ready() and self.is_fault()):
            return False
        code = CONTROL_RESET_SAFE_STOP if self.state in (5, 9) else CONTROL_RESET_SAFE_OFF
        self.cli_ctrl.call_async(SetRobotControl.Request(robot_control=code))
        return True
