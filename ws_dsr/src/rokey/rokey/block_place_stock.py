#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
적재대 4칸에서 블록을 찾아 잡고 (윗면 누름 측정) -> 4줄 x 3개 = 12개 놓기 + 밀기 (고정 좌표, 비전 없음)
Doosan M0609 + RG2, ROS2 Jazzy (DSR_ROBOT2)

잡기 (새 방식, chan 브랜치 paving_stock/stock_probe.py 알고리즘에 우리 값):
  [시작할 때 한 번만] 적재대 4칸을 차례로 다문 그리퍼로 순응 상태에서 천천히(10mm/s) 눌러
     반력이 2N 늘면 멈춤 -> 칸마다 맨 위 윗면 Z와 개수 ("눌러보니 3개 있습니다")
  [블록마다] 칸 순서 1 -> 2 -> 3 -> 4 -> 1 ... 한 장씩 (모든 칸이 한 층씩 같이 내려감)
  1) 높은 이동 높이(TRAVEL_Z)로 칸 위로 이동, 그리퍼를 90도 돌린 자세(PICK_DRZ)로 바꿈
  2) 그리퍼 벌림 -> 그 칸 윗면 - grip_depth(기본 27.27mm, -p grip_depth:=값 으로 조정)까지 내려가 잡기 -> TRAVEL_Z로 상승
  3) 다시 재지 않고, 그 칸 윗면을 BLOCK_H(15mm) 낮춰 둠 (다음 층)
놓기 (기존 block_place_rows.py와 같음): 그리퍼를 원래 자세로 돌려서
  (자갈 위라서 내려놓을 때는 윗면 측정처럼 순응 상태로 천천히 눌러 바닥에 닿으면 멈추고 놓음)
  1~3줄: 놓기 -> -X 밀기 -> (1, 2번) +Y 밀기 / 4줄: block_place_only.py 위치, -X만 밀기

실행:
  ros2 launch m0609_rg2_bringup bringup.launch.py mode:=real host:=192.168.1.100
  ros2 run rokey block_place_stock
  ros2 run rokey block_place_stock --ros-args -p grip_depth:=30.0   # 잡는 깊이만 바꿔서 실행
  ros2 run rokey block_place_stock --ros-args -p wait_hmi:=true     # HMI [시작]을 누르면 시작

HMI 연동 (hmi_link.py, paving_hmi 의 /paving/status, /paving/cmd):
  기본으로 진행 상황을 HMI 에 보내고, HMI 의 일시정지/재개/정지/비상정지를 따른다 (동작 사이에서 멈춤).
  -p wait_hmi:=true  : 바로 시작하지 않고 HMI [시작]을 기다림, 끝나도 노드가 남아서 결과를 보여 줌 (Ctrl+C 로 종료)
  -p hmi:=false      : HMI 연결 끔 (예전과 같음)
"""
import time

import rclpy
import DR_init

from rokey.hmi_link import (HmiLink, NullLink, StopJob, CELL_WAIT, CELL_DOING, CELL_DONE,
                            STOPPED, DONE)

# ===================================== 0. 로봇 설정 =====================================
ROBOT_ID = "dsr01"
ROBOT_MODEL = "m0609"

DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL

# ===================================== 1. 적재대 (잡기) =====================================
# 1번 칸: 그리퍼를 다문(DO1) 상태로 TP에서 읽은 값 (2026-12-11)
SLOT1_X, SLOT1_Y = 277.70, 158.91
# 칸 배치: 1번 기준 Y -120mm, X -55mm, X -55mm & Y -120mm
SLOT_DX, SLOT_DY = -55.0, -120.0
SLOTS = [
    (SLOT1_X,           SLOT1_Y),              # 1번
    (SLOT1_X,           SLOT1_Y + SLOT_DY),    # 2번 (Y -120)
    (SLOT1_X + SLOT_DX, SLOT1_Y),              # 3번 (X -55)
    (SLOT1_X + SLOT_DX, SLOT1_Y + SLOT_DY),    # 4번 (X -55, Y -120)
]
BLOCK_H = 12.0          # 블록 한 층 높이 [mm] (chan 실측 약 14.8)
MAX_STACK = 3           # 칸당 최대 개수
# 1번 칸에서 그리퍼 다물고(DO1) 읽은 Z 16.99 = 블록 3개가 쌓인 맨 위 윗면
# (처음에 '빈 바닥판'으로 잘못 가정 -> 모든 칸을 0개로 계산해서 '모두 비었음'으로 중단됐음)
SLOT_TOP3_Z = 16.99
SLOT_BASE_Z = SLOT_TOP3_Z - MAX_STACK * BLOCK_H    # 빈 바닥판 윗면 = 16.99 - 45 = -28.01
STACK_INIT = [3, 3, 3, 3]   # 시작할 때 칸마다 쌓여 있는 개수 (1~4번 칸) -> 합계 12개
# 윗면(다문 그리퍼로 잰 높이)에서 이만큼 아래까지 내려가서 잡음 [mm]
#   RG2는 벌리면 손가락 끝이 올라가므로, 다문 상태로 잰 윗면보다 깊이 내려가야 함
#   57.27 (기존 잡는 위치의 chan 25.59 - 우리 -31.68)로 했더니 블록 2개를 한꺼번에 잡음 -> 한 층(15) 얕게
#   !! 임시값. 3개 쌓인 칸에서 맨 위 1개만 잡히는 높이를 TP로 읽어서 GRIP_DEPTH = 16.99 - (그 Z) 로 바꿀 것
#   42.27(57.27 - 15)로도 2개를 잡음 -> 한 층 더 얕게. 실행할 때 -p grip_depth:=값 으로 바꿀 수 있음
GRIP_DEPTH = 57.27 - 2 * BLOCK_H     # = 27.27
PICK_DRZ = 90.0         # 잡을 때 그리퍼 회전 (놓는 자세 RZ 기준) [deg]

# 기둥(L자) 위로 지나가는 이동 높이: 바닥판 + 기둥 높이 + 여유 (chan: 기둥 170, 여유 30)
POST_H, SAFE_DZ = 170.0, 30.0
TRAVEL_Z = SLOT_BASE_Z + POST_H + SAFE_DZ

# 윗면 누름 측정 (chan stock_probe.py 실기 확인 값)
PROBE_CLEAR_DZ = 15.0   # 최대로 쌓인 윗면보다 이만큼 위에서 측정 하강 시작 [mm]
PROBE_VEL = 10.0        # 측정 하강 속도 [mm/s]
PROBE_CONTACT_FORCE = 2.0   # 반력이 이만큼 늘면 닿음 [N]
PROBE_STIFF_Z = 500.0   # 측정 하강 중 Z 강성 [N/m]
PROBE_TIMEOUT = 15.0    # 칸 하나 최대 측정 시간 [s]
PROBE_MIN_Z = SLOT_BASE_Z - 0.4 * BLOCK_H       # 바닥판보다 이만큼 더 내려가면 측정 실패

# ===================================== 2. 놓기 (block_place_rows.py와 같음) =====================================
PLACE_Z = -45.42                                    # 놓는 높이 (1~3줄)

# 1줄 X (한 줄 안에서는 X 통일). 2, 3줄 = ROW1_X + ROW_DX * (줄-1)
ROW1_X = 415.00
# 줄마다 같은 Y와 SHIFT_DY: (Y, SHIFT_DY). SHIFT_DY None 이면 +Y 밀기 안 함
ROW1 = [
    (175.14, 40.0),     # 1번 (block_place.py)
    (150.46, 30.0),     # 2번 (block_place_2.py)
    (124.32, None),     # 3번 (block_place_3.py, X만 밀기)
]
NUM_ROWS = 3
ROW_DX = 80.0

# ---------- 4줄 (block_place_only.py 기준) ----------
DO_ROW4 = True
ROW4_PLACE_Z = -28.96
ROW4 = [
    (628.40, 178.90),   # 1번 (block_place_only.py 티칭값)
    (628.40, 150.46),   # 2번 (추정)
    (628.40, 124.32),   # 3번 (추정)
]
ROW4_PULL_X, ROW4_PULL_Z = 701.53, -9.19
ROW4_PULL_DY = 173.68 - 178.90
ROW4_PUSH_MAX_DIST = 100.0

LIFT_DZ = 50.0
SHIFT_DX = 60.0
PUSH_DOWN_DZ = 30.0
APPROACH_DZ = 50.0

VEL, ACC = 150, 100
DOWN_VEL, DOWN_ACC = 50, 30

# ---------- 하강 순응제어 ----------
COMPLY_DZ = 12.0
DOWN_STX = [3000, 3000, 1000, 200, 200, 200]
DOWN_CONTACT_FZ = 8.0
Z_TOL = 0.5

# ---------- 놓기 누름 하강 (자갈 위: 바닥 높이가 일정하지 않음, 윗면 측정과 같은 방식) ----------
PLACE_CLEAR_DZ = 15.0       # 놓는 높이보다 이만큼 위에서 누름 하강 시작 [mm] (자갈이 높게 깔린 곳 대비)
PLACE_MAX_SINK = 15.0       # 놓는 높이보다 이만큼 더 내려가도 안 닿으면 그 자리에서 놓음 [mm]
PLACE_VEL = 10.0            # 누름 하강 속도 [mm/s]
PLACE_CONTACT_FORCE = 3.0   # 반력이 이만큼 늘면 바닥(자갈)에 닿음 [N] (블록을 든 채라 측정 때 2N보다 조금 크게)
PLACE_STIFF_Z = 500.0       # 누름 하강 중 Z 강성 [N/m]
PLACE_TIMEOUT = 15.0        # 블록 하나 최대 누름 하강 시간 [s]

# ---------- 벽까지 밀기 ----------
PUSH_VEL, PUSH_ACC = 5, 5
PUSH_STIFFNESS = 200
PUSH_CONTACT_FORCE = 4     # 3N은 바닥 마찰만으로 벽 전에 멈춤 -> 4N (block_place_rows와 같음)
# 줄마다 따로 (1~3줄 번호: 접촉 판단 힘 [N]). 없는 줄은 PUSH_CONTACT_FORCE
#   3줄: 실기에서 X, Y 밀기 모두 덜 밀림 (자갈 없을 때도) -> 6N으로 올리니 잘 밀림 (2026-12-12)
#   1, 2줄도 같은 값으로 맞춤 (4줄은 밀기 방식이 달라 PUSH_CONTACT_FORCE 4N 그대로)
ROW_PUSH_FORCE = {1: 6.0, 2: 6.0, 3: 6.0}
PUSH_MAX_DIST = 80.0       # 시작점이 놓은 X + SHIFT_DX(60)라 60이면 놓은 X에서 멈춤 -> 20mm 더
BACKOFF = 3.0
PUSH_TIMEOUT = 20.0

# ---------- 툴 / TCP ----------
TOOL_NAME = "Tool Weight"
TCP_NAME = "GripperDA_v1"

# ---------- 그리퍼 디지털 출력 ----------
DO_GRIP = 1     # 오므리기(잡기)
DO_OPEN = 3     # 벌리기
GRIP_WAIT = 1.0         # 오므리기/벌리기 후 기다리는 시간 [s]
PICK_OPEN_WAIT = 2.5    # 잡기 직전 벌리기: 측정 때문에 완전히 다문 상태에서 끝까지 벌어질 때까지 [s]


def wrap_deg(a):
    """각도를 (-180, 180] 으로."""
    while a > 180.0:
        a -= 360.0
    while a <= -180.0:
        a += 360.0
    return a


def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node("block_place_stock", namespace=ROBOT_ID)
    DR_init.__dsr__node = node

    try:
        from DSR_ROBOT2 import (
            movel, amovel, wait, check_motion,
            get_current_posx, get_tool_force,
            set_digital_output,
            set_robot_mode, set_tool, set_tcp,
            ROBOT_MODE_MANUAL, ROBOT_MODE_AUTONOMOUS,
            set_ref_coord, task_compliance_ctrl, release_compliance_ctrl,
            DR_BASE, DR_TOOL, DR_MV_MOD_ABS, DR_QSTOP, DR_SSTOP,
            ON, OFF,
        )
        from DR_common2 import posx
        from dsr_msgs2.srv import MoveStop
    except ImportError as e:
        node.get_logger().error(f"DSR_ROBOT2 import 실패: {e}")
        rclpy.shutdown()
        return

    log = node.get_logger()

    # 잡는 깊이는 실행할 때 바꿀 수 있게 (빌드 없이 조정): ros2 run rokey block_place_stock --ros-args -p grip_depth:=30.0
    grip_depth = float(node.declare_parameter("grip_depth", GRIP_DEPTH).value)
    log.info(f"잡는 깊이 grip_depth = {grip_depth:.2f} mm (윗면 - 이 값에서 잡음)")

    # HMI 연동 (hmi_link.py)
    use_hmi = bool(node.declare_parameter("hmi", True).value)
    wait_hmi = bool(node.declare_parameter("wait_hmi", False).value)
    n_jobs = NUM_ROWS * len(ROW1) + (len(ROW4) if DO_ROW4 else 0)
    if use_hmi:
        link = HmiLink(ROBOT_ID, n_cells=n_jobs, rows=NUM_ROWS + (1 if DO_ROW4 else 0), cols=len(ROW1),
                       stock_rows=2, stock_cols=2, max_stack=MAX_STACK,
                       calib={"floor_z": PLACE_Z, "block_t": BLOCK_H}, wait_start=wait_hmi, logger=log)
    else:
        link = NullLink()

    # 브링업이 모드를 자동으로 바꾸므로: 수동 -> 툴/TCP 설정 -> 자동
    set_robot_mode(ROBOT_MODE_MANUAL)
    set_tool(TOOL_NAME)
    set_tcp(TCP_NAME)
    set_robot_mode(ROBOT_MODE_AUTONOMOUS)
    wait(0.5)
    log.info("Robot mode -> AUTONOMOUS")

    # 현재 자세 = 놓는 자세. 잡는 자세는 RZ + PICK_DRZ
    current_pos, _ = get_current_posx(ref=DR_BASE)
    RX, RY, RZ = current_pos[3], current_pos[4], current_pos[5]
    RZ_PICK = wrap_deg(RZ + PICK_DRZ)
    log.info(f"현재 위치: {[round(v, 2) for v in current_pos]} / 잡는 자세 RZ={RZ_PICK:.2f}")

    # ===================================== 3. 그리퍼 =====================================
    def grip(wait_s=GRIP_WAIT):
        log.info("오므리기 (DO1)")
        set_digital_output(DO_OPEN, OFF)
        set_digital_output(DO_GRIP, ON)
        link.gripper(True)
        wait(wait_s)

    def release(wait_s=GRIP_WAIT):
        log.info(f"벌리기 (DO3), {wait_s:.1f}s 대기")
        set_digital_output(DO_GRIP, OFF)
        set_digital_output(DO_OPEN, ON)
        link.gripper(False)
        wait(wait_s)

    # ===================================== 4. 이동 =====================================
    def move(x, y, z, vel=VEL, acc=ACC, rz=None):
        rz = RZ if rz is None else rz
        link.checkpoint()                                       # HMI 일시정지면 여기서 기다림, 정지면 StopJob
        log.info(f"이동 -> ({x:.2f}, {y:.2f}, {z:.2f}, RZ {rz:.1f})")
        movel(posx(x, y, z, RX, RY, rz), vel=vel, acc=acc,
              ref=DR_BASE, mod=DR_MV_MOD_ABS)

    def go_travel(x, y, rz=None):
        """지금 자리에서 TRAVEL_Z로 수직 상승 -> 그 높이로 (x, y) 위까지 이동 (자세도 여기서 바꿈)."""
        pos, _ = get_current_posx(ref=DR_BASE)
        if pos[2] < TRAVEL_Z - 1.0:
            move(pos[0], pos[1], TRAVEL_Z, rz=pos[5])
        move(x, y, TRAVEL_Z, rz=rz)

    def move_down(x, y, z, rz=None):
        """목표 Z + COMPLY_DZ 까지 위치제어 -> 마지막 구간 순응제어 -> 접촉 없으면 위치제어로 보정."""
        rz = RZ if rz is None else rz
        move(x, y, z + COMPLY_DZ, DOWN_VEL, DOWN_ACC, rz=rz)

        log.info(f"순응 하강 -> ({x:.2f}, {y:.2f}, {z:.2f})")
        set_ref_coord(DR_BASE)
        task_compliance_ctrl(stx=DOWN_STX)
        try:
            movel(posx(x, y, z, RX, RY, rz), vel=DOWN_VEL, acc=DOWN_ACC,
                  ref=DR_BASE, mod=DR_MV_MOD_ABS)
            wait(0.3)
            pos, _ = get_current_posx(ref=DR_BASE)
            force = get_tool_force(DR_BASE)
        finally:
            release_compliance_ctrl()

        fz = force[2] if force != -1 else 0.0
        err = pos[2] - z
        log.info(f"하강 결과: 목표 Z={z:.2f}, 실제 Z={pos[2]:.2f} (차이 {err:+.2f}), Fz={fz:.2f} N")

        if abs(fz) >= DOWN_CONTACT_FZ:
            log.info("접촉 감지 -> 이 높이에서 정지")
        elif abs(err) > Z_TOL:
            log.info("접촉 없음 -> 위치제어로 목표 Z까지 보정")
            move(x, y, z, DOWN_VEL, DOWN_ACC, rz=rz)

    # ===================================== 5. 정지 서비스 =====================================
    # 컨트롤러 서비스 이름 = <namespace>/dsr_controller2/motion/move_stop (dsr_controller2.cpp svc_prefix_)
    stop_cli = node.create_client(MoveStop, "dsr_controller2/motion/move_stop")
    if not stop_cli.wait_for_service(timeout_sec=10.0):
        log.error("motion/move_stop 서비스를 찾지 못함 -> 접촉 정지가 안 되므로 종료")
        node.destroy_node()
        rclpy.shutdown()
        return

    def move_stop(mode=DR_QSTOP):
        req = MoveStop.Request()
        req.stop_mode = mode
        future = stop_cli.call_async(req)
        rclpy.spin_until_future_complete(node, future, timeout_sec=2.0)
        if not future.done():
            log.error("move_stop 응답 없음 (정지 안 됐을 수 있음)")

    # ===================================== 6. 적재대 윗면 측정 + 잡기 =====================================
    def tool_fz():
        f = get_tool_force(DR_TOOL)
        return f[2] if isinstance(f, list) else None

    def probe_top(x, y, expect_n):
        """
        다문 그리퍼로 (x, y)를 순응 상태로 천천히 눌러 맨 위 윗면 Z를 잰다 (chan stock_probe.tap 과 같은 방식).
        예상 개수(expect_n)의 윗면 + PROBE_CLEAR_DZ 에서 측정 하강 시작.
        반환: (윗면 Z 또는 None, 실패 이유 또는 None). 끝나면 측정 시작 높이로 올라와 있음.
        """
        # 예상보다 한 층 더 높아도 위치제어로 박지 않게 한 층(BLOCK_H) 여유를 더함
        start_z = SLOT_BASE_Z + (min(expect_n, MAX_STACK) + 1) * BLOCK_H + PROBE_CLEAR_DZ
        move(x, y, start_z, DOWN_VEL, DOWN_ACC, rz=RZ_PICK)
        wait(0.3)                                               # 멈춘 상태의 힘을 기준으로
        f0 = [v for v in (tool_fz() for _ in range(3)) if v is not None]
        if not f0:
            return None, "툴 힘 값을 읽지 못함"
        f0 = sum(f0) / len(f0)

        top, why = None, None
        set_ref_coord(DR_BASE)
        task_compliance_ctrl(stx=[3000, 3000, PROBE_STIFF_Z, 200, 200, 200])
        try:
            wait(0.2)
            amovel(posx(x, y, PROBE_MIN_Z, RX, RY, RZ_PICK), vel=PROBE_VEL, acc=PROBE_VEL * 4,
                   ref=DR_BASE, mod=DR_MV_MOD_ABS)
            t0 = time.monotonic()
            while True:
                f = tool_fz()
                if f is not None:
                    link.force(abs(f - f0), PROBE_CONTACT_FORCE)
                if f is not None and abs(f - f0) >= PROBE_CONTACT_FORCE:
                    move_stop(DR_SSTOP)
                    wait(0.3)                                   # 멈춘 뒤 안정화
                    top = get_current_posx(ref=DR_BASE)[0][2]
                    log.info(f"  윗면 닿음: 반력 {abs(f - f0):.2f} N, Z {top:.2f}")
                    break
                if time.monotonic() - t0 > 0.5 and check_motion() == 0:
                    why = f"Z {PROBE_MIN_Z:.1f} 까지 내려가도 닿지 않음"
                    break
                if time.monotonic() - t0 >= PROBE_TIMEOUT:
                    move_stop(DR_SSTOP)
                    why = f"{PROBE_TIMEOUT:.0f}s 안에 닿지 않음"
                    break
                time.sleep(0.02)
        finally:
            wait(0.2)
            release_compliance_ctrl()
            set_ref_coord(DR_BASE)
            move(x, y, start_z, DOWN_VEL, DOWN_ACC, rz=RZ_PICK)
        return top, why

    def place_down(x, y, z_nom):
        """
        블록을 든 채로 (x, y)에서 순응 상태로 천천히 내려가다 반력이 PLACE_CONTACT_FORCE 늘면 멈춘다 (probe_top과 같은 방식).
        z_nom(티칭한 놓는 높이) + PLACE_CLEAR_DZ 에서 시작, z_nom - PLACE_MAX_SINK 까지.
        반환: 멈춘 Z (닿은 높이, 안 닿았으면 하한 Z). 멈춘 자리에 그대로 있음 (아직 놓지 않음).
        """
        start_z = z_nom + PLACE_CLEAR_DZ
        min_z = z_nom - PLACE_MAX_SINK
        move(x, y, start_z, DOWN_VEL, DOWN_ACC)
        wait(0.3)                                               # 멈춘 상태의 힘을 기준으로 (블록 무게 포함)
        f0 = [v for v in (tool_fz() for _ in range(3)) if v is not None]
        if not f0:
            log.warn("놓기: 툴 힘 값을 읽지 못함 -> 기존 방식(move_down)으로 놓음")
            move_down(x, y, z_nom)
            return get_current_posx(ref=DR_BASE)[0][2]
        f0 = sum(f0) / len(f0)

        log.info(f"놓기 누름 하강 -> Z {start_z:.2f} 에서 최대 {min_z:.2f} 까지 (기준 Z {z_nom:.2f})")
        landed = None
        set_ref_coord(DR_BASE)
        task_compliance_ctrl(stx=[3000, 3000, PLACE_STIFF_Z, 200, 200, 200])
        try:
            wait(0.2)
            amovel(posx(x, y, min_z, RX, RY, RZ), vel=PLACE_VEL, acc=PLACE_VEL * 4,
                   ref=DR_BASE, mod=DR_MV_MOD_ABS)
            t0 = time.monotonic()
            while True:
                f = tool_fz()
                if f is not None:
                    link.force(abs(f - f0), PLACE_CONTACT_FORCE)
                if f is not None and abs(f - f0) >= PLACE_CONTACT_FORCE:
                    move_stop(DR_SSTOP)
                    wait(0.3)                                   # 멈춘 뒤 안정화
                    landed = get_current_posx(ref=DR_BASE)[0][2]
                    log.info(f"  바닥 닿음: 반력 {abs(f - f0):.2f} N, Z {landed:.2f} (기준 대비 {landed - z_nom:+.2f})")
                    break
                if time.monotonic() - t0 > 0.5 and check_motion() == 0:
                    log.warn(f"  Z {min_z:.2f} 까지 내려가도 안 닿음 -> 여기서 놓음")
                    break
                if time.monotonic() - t0 >= PLACE_TIMEOUT:
                    move_stop(DR_SSTOP)
                    log.warn(f"  {PLACE_TIMEOUT:.0f}s 안에 안 닿음 -> 여기서 놓음")
                    break
                time.sleep(0.02)
        finally:
            wait(0.2)
            release_compliance_ctrl()
            set_ref_coord(DR_BASE)
        if landed is None:
            landed = get_current_posx(ref=DR_BASE)[0][2]
        return landed

    prog = {"holding": False}            # 이어서 하기용 진행 상황 (9. 작업에서 채움)

    slot_state = {"next": 0,
                  "count": [0] * len(SLOTS),                # 칸마다 남은 개수 (시작 측정으로 채움)
                  "top": [None] * len(SLOTS),               # 칸마다 지금 맨 위 윗면 Z (다문 그리퍼 기준)
                  "why": [None] * len(SLOTS)}               # 칸을 뺀 이유

    def count_stock(expects):
        """4칸을 차례로 눌러서 칸마다 개수와 맨 위 윗면 Z를 잰다 (처음 시작 + 이어서 하기 때마다).
        expects: 칸마다 예상 개수 -> 측정 시작 높이. 이어서 할 때는 누가 채웠을 수 있으니 MAX_STACK 으로."""
        for i, (x, y) in enumerate(SLOTS):
            expect = expects[i]
            slot_state["count"][i], slot_state["top"][i], slot_state["why"][i] = 0, None, None
            log.info(f"--- 적재대 {i + 1}번 칸 ({x:.2f}, {y:.2f}) 윗면 측정, 예상 {expect}개 ---")
            link.stock(current=i, measuring=True)
            link.action(f"적재대 {i + 1}번 기둥 높이 측정")
            go_travel(x, y, rz=RZ_PICK)                         # 기둥 위로 이동 + 90도 회전
            grip()                                              # 다문 채로 누름 측정
            top, why = probe_top(x, y, expect)
            if top is None:
                log.warn(f"{i + 1}번 칸 측정 실패: {why} -> 이 칸은 쓰지 않음")
                slot_state["why"][i] = f"측정 실패 ({why})"
                link.stock(i, count=None, failed=True)
                continue

            count_f = (top - SLOT_BASE_Z) / BLOCK_H
            count_n = max(round(count_f), 0)
            link.stock(i, count=count_n, height=top - SLOT_BASE_Z, failed=False)
            log.info(f"[재고] 적재대 {i + 1}번 칸: 눌러보니 {count_n}개 있습니다 "
                     f"({count_n}층, 윗면 Z {top:.2f}, 계산 {count_f:.2f}층, 예상 {expect}개)")
            if count_n == 0:
                slot_state["why"][i] = f"0개로 계산 (윗면 Z {top:.2f}, 바닥판 Z {SLOT_BASE_Z:.2f})"
                continue
            if abs(count_f - expect) > 0.3:
                log.warn(f"{i + 1}번 칸: 잰 개수 {count_f:.1f}개가 예상 {expect}개와 다름 -> 잰 값으로 진행")
            slot_state["count"][i] = count_n
            slot_state["top"][i] = top

        go_travel(*get_current_posx(ref=DR_BASE)[0][:2], rz=RZ_PICK)
        log.info(f"[재고] 측정 끝: 칸마다 {slot_state['count']}개, 합계 {sum(slot_state['count'])}개")
        link.stock(current=-1, measuring=False)

    def pick_block():
        """
        1 -> 2 -> 3 -> 4 순서로 블록이 남은 칸에서 잡는다 (다시 재지 않음).
        잡는 Z = 그 칸의 지금 윗면 - GRIP_DEPTH, 잡고 나면 그 칸 윗면을 BLOCK_H 만큼 낮춤.
        반환: 잡은 칸 번호(1부터) 또는 None(전부 빔).
        """
        n = len(SLOTS)
        for k in range(n):
            i = (slot_state["next"] + k) % n
            if slot_state["count"][i] <= 0:
                continue
            x, y = SLOTS[i]
            top = slot_state["top"][i]
            grip_z = top - grip_depth
            log.info(f"--- 적재대 {i + 1}번 칸에서 잡기: {slot_state['count'][i]}층, "
                     f"윗면 Z {top:.2f} -> 잡는 Z {grip_z:.2f} ---")

            link.stock(current=i)
            go_travel(x, y, rz=RZ_PICK)                         # 기둥 위로 이동 + 90도 회전
            release(PICK_OPEN_WAIT)                             # 끝까지 벌어질 때까지 기다림
            move_down(x, y, grip_z, rz=RZ_PICK)
            grip()
            prog["holding"] = True                              # 여기서부터 블록을 들고 있음 (이어서 하기용)

            slot_state["next"] = (i + 1) % n
            slot_state["count"][i] -= 1
            slot_state["top"][i] = top - BLOCK_H                # 한 장 가져갔으니 한 층 낮아짐
            link.stock(i, count=slot_state["count"][i], height=slot_state["top"][i] - SLOT_BASE_Z,
                       failed=False, current=-1, nxt=slot_state["next"])
            log.info(f"[재고] {i + 1}번 칸에서 잡았습니다 -> 이 칸 {slot_state['count'][i]}개 남음 / "
                     f"전체 남은 개수 {slot_state['count']} (합계 {sum(slot_state['count'])}개)")
            move(x, y, TRAVEL_Z, DOWN_VEL, DOWN_ACC, rz=RZ_PICK)
            return i + 1
        return None

    # ===================================== 7. 벽까지 밀기 (순응제어 + 접촉 감지 정지) =====================================
    def push_until_wall(axis, sign, label, max_dist=PUSH_MAX_DIST, contact_force=PUSH_CONTACT_FORCE):
        """순응제어(밀기 축만 부드럽게)로 axis 방향(sign)으로 천천히 이동, 반력이 contact_force 이상 변하면 정지."""
        link.checkpoint()
        start_pos, _ = get_current_posx(ref=DR_BASE)
        start = list(start_pos)
        target = list(start_pos)
        target[axis] += sign * max_dist

        stx = [3000, 3000, 3000, 200, 200, 200]
        stx[axis] = PUSH_STIFFNESS

        set_ref_coord(DR_BASE)
        task_compliance_ctrl(stx=stx)
        wait(0.3)
        f0 = get_tool_force(DR_BASE)
        base_f = f0[axis] if f0 != -1 else 0.0

        log.info(f"{label} 밀기 시작 ({'XY'[axis]}={start[axis]:.2f}, 기준 F={base_f:.2f} N)")
        amovel(posx(*target), vel=PUSH_VEL, acc=PUSH_ACC, ref=DR_BASE, mod=DR_MV_MOD_ABS)

        hit = None
        t0 = time.monotonic()
        try:
            while True:
                force = get_tool_force(DR_BASE)
                df = (force[axis] - base_f) if force != -1 else 0.0
                link.force(abs(df), contact_force)

                if abs(df) >= contact_force:
                    move_stop()
                    pos, _ = get_current_posx(ref=DR_BASE)
                    hit = pos[axis]
                    log.info(f"벽 접촉 감지: dF={df:.2f} N (기준 {contact_force} N), {'XY'[axis]}={hit:.2f}, "
                             f"민 거리 {abs(hit - start[axis]):.1f} mm")
                    break

                if check_motion() == 0:
                    log.warn(f"최대 거리 {max_dist}mm 이동, 벽 못 찾음")
                    break

                if time.monotonic() - t0 >= PUSH_TIMEOUT:
                    move_stop()
                    log.warn("밀기 시간 초과")
                    break

                time.sleep(0.01)
        finally:
            wait(0.3)
            release_compliance_ctrl()
            set_ref_coord(DR_BASE)

        return hit

    # ===================================== 8. 블록 1개 놓기 (1~3줄) =====================================
    def place_one(place_x, place_y):
        """1~3줄 놓기: 놓는 위치 위 -> 누름 하강 -> 벌리기. 반환: 실제로 놓인 Z."""
        go_travel(place_x, place_y)                             # 원래 자세로 돌려서 놓는 위치 위로
        move(place_x, place_y, PLACE_Z + APPROACH_DZ)
        link.phase("내려놓기")
        landed_z = place_down(place_x, place_y, PLACE_Z)       # 자갈에 닿을 때까지 누름 하강
        release()
        prog["holding"] = False
        return landed_z

    def push_one(place_x, place_y, shift_dy, landed_z, resume=False, contact_force=PUSH_CONTACT_FORCE):
        """1~3줄 밀기: -X 벽까지, (1, 2번) +Y 벽까지. 이어서 하기 때 이것만 다시 해도 됨 (벽에 닿으면 멈춤)."""
        if resume:                                              # 멈춘 자리에서 오므로 수직 상승 먼저
            go_travel(place_x, place_y)
        # 밀기 높이도 실제로 놓인 높이 기준 (자갈 때문에 블록이 PLACE_Z보다 높거나 낮게 놓일 수 있음)
        push_z = landed_z + LIFT_DZ - PUSH_DOWN_DZ
        lift_z = landed_z + LIFT_DZ

        link.phase("누르기")
        # 들고 -> 오므리고 -> +X 쪽으로 이동 -> 내림 -> -X로 벽(앞줄 블록)까지 밀기
        move(place_x, place_y, lift_z, DOWN_VEL, DOWN_ACC)
        grip()
        move(place_x + SHIFT_DX, place_y, lift_z)
        move_down(place_x + SHIFT_DX, place_y, push_z)
        hit_x = push_until_wall(axis=0, sign=-1, label="-X", contact_force=contact_force)

        pos, _ = get_current_posx(ref=DR_BASE)
        move(pos[0] + BACKOFF, pos[1], pos[2], DOWN_VEL, DOWN_ACC)
        move(pos[0] + BACKOFF, pos[1], lift_z, DOWN_VEL, DOWN_ACC)

        hit_y = None
        if shift_dy is not None:
            # -Y 쪽으로 이동 -> 내림 -> +Y로 벽까지 밀기
            move(place_x, place_y - shift_dy, lift_z)
            move_down(place_x, place_y - shift_dy, push_z)
            hit_y = push_until_wall(axis=1, sign=+1, label="+Y", contact_force=contact_force)

            pos, _ = get_current_posx(ref=DR_BASE)
            move(pos[0], pos[1] - BACKOFF, pos[2], DOWN_VEL, DOWN_ACC)
            move(pos[0], pos[1] - BACKOFF, lift_z, DOWN_VEL, DOWN_ACC)

        return hit_x, hit_y

    # ===================================== 8-1. 4줄 블록 1개 놓기 (block_place_only.py 위치 + X 밀기) =====================================
    def place_one_row4(place_x, place_y):
        """4줄 놓기. 반환: 실제로 놓인 Z."""
        go_travel(place_x, place_y)
        move(place_x, place_y, ROW4_PLACE_Z + APPROACH_DZ)
        link.phase("내려놓기")
        landed_z = place_down(place_x, place_y, ROW4_PLACE_Z)  # 자갈에 닿을 때까지 누름 하강
        release()
        prog["holding"] = False
        move(place_x, place_y, landed_z + APPROACH_DZ, DOWN_VEL, DOWN_ACC)
        return landed_z

    def push_one_row4(place_x, place_y, resume=False):
        """4줄 밀기: 뒤쪽에서 -X 로 당기듯 밀기."""
        link.phase("누르기")
        if resume:                                              # 멈춘 자리에서 오므로 수직 상승 먼저
            go_travel(place_x, place_y)
        pull_y = place_y + ROW4_PULL_DY
        grip()
        move(ROW4_PULL_X, pull_y, ROW4_PULL_Z + APPROACH_DZ)
        move(ROW4_PULL_X, pull_y, ROW4_PULL_Z, DOWN_VEL, DOWN_ACC)
        hit_x = push_until_wall(axis=0, sign=-1, label="4줄 -X", max_dist=ROW4_PUSH_MAX_DIST)

        pos, _ = get_current_posx(ref=DR_BASE)
        move(pos[0] + BACKOFF, pos[1], pos[2], DOWN_VEL, DOWN_ACC)
        move(pos[0] + BACKOFF, pos[1], ROW4_PULL_Z + APPROACH_DZ, DOWN_VEL, DOWN_ACC)
        return hit_x

    # ===================================== 9. 작업 =====================================
    # 놓을 순서: 1~3줄 (줄 x 칸), 그다음 4줄
    jobs = []
    for r in range(NUM_ROWS):
        for c, (y1, shift_dy) in enumerate(ROW1):
            jobs.append((f"{r + 1}줄 {c + 1}번", ROW1_X + r * ROW_DX, y1, shift_dy, False))
    if DO_ROW4:
        for c, (x4, y4) in enumerate(ROW4):
            jobs.append((f"4줄 {c + 1}번", x4, y4, None, True))

    # 진행 상황 (이어서 하기용). 정지해도 노드가 살아 있는 동안 유지됨
    prog["done"] = [False] * len(jobs)   # 칸마다 끝났는지
    prog["cur"] = None                   # 하던 칸 (0부터), 없으면 None
    prog["step"] = None                  # 하던 칸의 단계: "pick" | "place" | "push"
    prog["landed"] = None                # 하던 칸 블록이 실제로 놓인 Z (밀기 다시 할 때)
    prog["measured"] = False             # 적재대를 한 번이라도 다 쟀는지
    results = {}                         # 칸 번호 -> (tag, 잡은 적재대 칸, X접촉, Y접촉, Y밀기 여부)

    def do_cell(n, resume=False):
        """n번째 블록: 집기 -> 놓기 -> 밀기. 이어서 할 때는 들고 있으면 집기를, 놓았으면 놓기까지 건너뜀."""
        tag, px, py, shift_dy, row4 = jobs[n]
        prog["cur"] = n
        log.info(f"===== {tag}: 놓는 위치 ({px:.2f}, {py:.2f})" + (" (이어서)" if resume else "") + " =====")
        link.cell(n, CELL_DOING, "집기")

        slot = results.get(n, (None, None))[1]
        if prog["step"] != "push" and not prog["holding"]:
            prog["step"] = "pick"
            link.action(f"{n + 1}번 칸 ({tag}): 적재대에서 집기")
            slot = pick_block()
            if slot is None:
                log.error("적재대 4칸이 모두 비었거나 측정 실패 -> 작업 멈춤")
                for k, why in enumerate(slot_state["why"]):
                    log.error(f"  {k + 1}번 칸: {why or '다 가져감'}")
                link.alarm("NO_STOCK", f"적재대가 비었거나 측정 실패: {sum(prog['done'])}개 놓고 멈춤. "
                                       f"블록을 채운 뒤 [정지] -> [시작]으로 이어서 하기 (적재대를 다시 잼)")
                raise StopJob("적재대 빔")
            log.info(f"{tag}: 적재대 {slot}번 칸에서 잡음")
            results[n] = (tag, slot, None, None, False)

        if prog["step"] != "push":
            prog["step"] = "place"
            link.phase("이동", f"{n + 1}번 칸 ({tag}): 놓는 위치로 이동"
                       + (" (들고 있던 블록)" if resume else ""))
            prog["landed"] = place_one_row4(px, py) if row4 else place_one(px, py)
            prog["step"] = "push"
            resume = False                                      # 놓기까지 이어서 했으면 밀기는 평소대로

        link.action(f"{n + 1}번 칸 ({tag}): 밀기" + (" (다시)" if resume else ""))
        if row4:
            hit_x, hit_y = push_one_row4(px, py, resume=resume), None
        else:
            row_no = n // len(ROW1) + 1                         # 1~3줄
            force = ROW_PUSH_FORCE.get(row_no, PUSH_CONTACT_FORCE)
            if force != PUSH_CONTACT_FORCE:
                log.info(f"{tag}: 이 줄은 밀기 접촉 힘 {force:.1f} N (기본 {PUSH_CONTACT_FORCE} N)")
            hit_x, hit_y = push_one(px, py, shift_dy, prog["landed"], resume=resume, contact_force=force)
        push_y = (not row4) and shift_dy is not None
        results[n] = (tag, slot, hit_x, hit_y, push_y)
        if hit_x is None or (push_y and hit_y is None):
            log.error(f"{tag}: 벽/블록에 닿지 않은 밀기가 있음 (위 로그 확인)")
            link.action(f"{n + 1}번 칸 ({tag}): 밀기에서 벽/블록에 안 닿음 (로그 확인)")

        prog["done"][n] = True
        prog["cur"], prog["step"], prog["landed"] = None, None, None
        link.cell(n, CELL_DONE, "")
        link.force(0.0)

    def run_job(first):
        """처음 시작 또는 이어서 하기. 끝난 칸은 건너뛴다."""
        if not first:
            go_travel(*get_current_posx(ref=DR_BASE)[0][:2])    # 멈춘 자리에서 수직으로 먼저 올라감

        # 1) 멈춘 칸이 블록을 들고 있었거나 밀기 중이었으면 그것부터 끝냄
        if prog["cur"] is not None and (prog["holding"] or prog["step"] == "push"):
            link.stage(2, "③ 블록 설치 (멈춘 칸 이어서)")
            do_cell(prog["cur"], resume=True)

        # 2) 적재대 확인: 처음엔 예상 개수로, 이어서 할 때는 누가 채웠을 수 있으니 다시 잼 (최대 높이에서 시작)
        expects = STACK_INIT if first else [MAX_STACK] * len(SLOTS)
        log.info(f"적재대 {'예상 ' + str(STACK_INIT) if first else '다시 측정'}, 남은 블록 "
                 f"{prog['done'].count(False)}개 / 이동 높이 Z={TRAVEL_Z:.2f}, 측정 하한 Z={PROBE_MIN_Z:.2f}")
        link.stage(0, "① 적재대 확인" if first else "① 적재대 다시 확인 (이어서 하기)")
        count_stock(expects)
        prog["measured"] = True
        have, need = sum(slot_state["count"]), prog["done"].count(False)
        link.stage_done(0, f"적재대 확인 완료: {have}개 (필요 {need}개)")
        if have < need:
            log.warn(f"적재대 블록({have}개)이 남은 개수({need}개)보다 적음 -> 있는 만큼 놓고 멈춤")
        link.stage(1)
        link.stage_done(1, "② 바닥 평탄화: 아직 로봇 노드에 없음 -> 건너뜀")

        # 3) 남은 칸
        link.stage(2, "③ 블록 설치")
        for n in range(len(jobs)):
            if not prog["done"][n]:
                do_cell(n)
        link.stage_done(2)
        link.stage(3)
        link.stage_done(3, "④ 단차 검사: 아직 로봇 노드에 없음 -> 건너뜀")
        go_travel(*get_current_posx(ref=DR_BASE)[0][:2])        # 끝나면 이동 높이로

    def resume_point():
        """HMI 안내: '이어서: <단계> n번 칸부터'."""
        if prog["cur"] is not None:
            return {"stage": 2, "cell": prog["cur"] + 1}
        if not prog["measured"]:
            return {"stage": 0, "cell": None}
        nxt = next((k for k, d in enumerate(prog["done"]) if not d), None)
        return None if nxt is None else {"stage": 2, "cell": nxt + 1}

    first = True
    try:
        if wait_hmi:
            log.info("HMI [시작]을 기다리는 중 ...")
        while True:
            link.wait_start()
            link.update(resume=None)
            try:
                run_job(first)
                first = False
                log.info(f"===== 완료: {sum(prog['done'])} / {len(jobs)}개 =====")
                for n in sorted(results):
                    tag, slot, hx, hy, py_ = results[n]
                    log.info(f"{tag}: {slot}번 칸, X접촉={hx}" + (f", Y접촉={hy}" if py_ else ""))
                link.finish(DONE, f"완료: {sum(prog['done'])} / {len(jobs)}개 놓음")
                break
            except (StopJob, Exception) as e:
                first = first and not prog["measured"]          # 적재대를 다 쟀으면 다음은 '이어서'
                if not isinstance(e, StopJob):
                    log.error(f"작업 중 오류: {e}")
                    link.alarm("ROBOT_ERROR", f"작업 중 오류: {e}. 원인 확인 후 [정지] -> [시작]으로 이어서 하기")
                state = ("블록 들고 있음" if prog["holding"] else
                         "놓은 뒤 밀기 전/중" if prog["step"] == "push" else "")
                log.warn(f"작업 멈춤: {e} ({sum(prog['done'])} / {len(jobs)}개 놓음"
                         + (f", {prog['cur'] + 1}번 칸 {state}" if state else "") + ")")
                if prog["cur"] is not None and not state:
                    link.cell(prog["cur"], CELL_WAIT, "")       # 집기 전에 멈춘 칸은 처음부터 다시
                    prog["cur"], prog["step"] = None, None
                link.finish(STOPPED, f"{e}: {sum(prog['done'])} / {len(jobs)}개 놓고 멈춤"
                            + (f" ({prog['cur'] + 1}번 칸 {state})" if state else "")
                            + ". [시작]을 누르면 이어서 합니다")
                link.update(resume=resume_point())
                if not use_hmi:
                    break
                log.info("HMI [시작]을 누르면 이어서 합니다 (끝내려면 Ctrl+C)")

    except KeyboardInterrupt:
        log.info("Program Stopped")
    finally:
        try:
            if use_hmi and wait_hmi:
                log.info("끝. HMI 에 결과를 계속 보여 줌 (Ctrl+C 로 종료)")
                while True:
                    time.sleep(1.0)
        except KeyboardInterrupt:
            pass
        link.close()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
