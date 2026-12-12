#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
보도블럭 4줄 x 3개 = 12개 픽앤플레이스 + 벽/앞 블록까지 밀기 (고정 좌표, 비전 없음)
Doosan M0609 + RG2, ROS2 Jazzy (DSR_ROBOT2)

1줄 좌표 = 직접 티칭한 block_place(1번), block_place_2(2번), block_place_3(3번)
2, 3줄 = 1줄 좌표에서 X만 ROW_DX(블록 길이 75mm)씩 늘림, Y는 같음

블록 1개 순서 (block_place.py와 동일):
  * 모든 하강은 순응제어(Z 부드럽게) 상태로 진행
  1) 블록 초기위치 위 -> 하강 -> 잡기(DO1) -> 상승
  2) 놓을 위치 위 -> 하강 -> 벌려서 놓기(DO3)
  3) Z +50 상승 -> 오므리기(DO1) -> X +60 이동 -> Z 30만 하강
     -> -X 방향 밀기, 벽(1줄) / 앞줄 블록(2, 3줄)에 닿으면 정지 -> 상승
  * 4줄(block_place_only.py 기준)은 놓는 높이 -28.96, 벽 뒤(701.53, Z -9.19)에서 내려가 -X로만 밀기
  4) (1, 2번 블록만) -Y 쪽(1번 40mm, 2번 30mm)으로 이동 -> Z 30만 하강
     -> +Y 방향 밀기, 벽에 닿으면 정지 -> 상승   (3번 블록은 Y 밀기 없음)

실행:
  ros2 launch m0609_rg2_bringup bringup.launch.py mode:=real host:=192.168.1.100
  ros2 run rokey block_place_rows
"""
import time

import rclpy
import DR_init

# ===================================== 0. 로봇 설정 =====================================
ROBOT_ID = "dsr01"
ROBOT_MODEL = "m0609"

DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL

# ===================================== 1. 좌표 (베이스 기준, mm) =====================================
PICK_X, PICK_Y, PICK_Z = 221.06, 63.26, -31.68      # 블록 초기위치 (잡는 높이)
PLACE_Z = -45.42                                    # 놓는 높이 (전부 같음)

# 1줄 X (한 줄 안에서는 X 통일, 1번 블록 block_place.py 티칭값). 2, 3줄 = ROW1_X + ROW_DX * (줄-1)
ROW1_X = 407.99
# 줄마다 같은 Y와 SHIFT_DY: (Y, SHIFT_DY)
#   SHIFT_DY = +Y로 밀기 전에 블록의 -Y 쪽으로 떨어질 거리 [mm], None 이면 +Y 밀기 안 함
ROW1 = [
    (175.14, 40.0),     # 1번 (block_place.py)
    (150.46, 30.0),     # 2번 (block_place_2.py)
    (124.32, None),     # 3번 (block_place_3.py, X만 밀기)
]
NUM_ROWS = 3            # 1줄 좌표로 할 줄 수 (1~3줄)
ROW_DX = 75.0           # 다음 줄로 넘어갈 때 X 증가량 [mm] (블록 길이)

# ---------- 4줄 (block_place_only.py 기준, 벽 바로 앞이라 높이/미는 위치가 다름) ----------
DO_ROW4 = True
ROW4_PLACE_Z = -28.96   # 4줄 놓는 높이 (block_place_only.py)
# 4줄 놓는 위치 (X, Y). 1번만 티칭값, 2, 3번은 1번 X + 1줄 Y -> 실제로 확인/티칭 필요
ROW4 = [
    (628.40, 178.90),   # 1번 (block_place_only.py 티칭값)
    (628.40, 150.46),   # 2번 (추정: X는 1번, Y는 1줄 2번)
    (628.40, 124.32),   # 3번 (추정: X는 1번, Y는 1줄 3번)
]
# 놓은 뒤 오므리고 벽 뒤에서 내려갈 위치: X, Z는 block_place_only.py, Y는 놓는 Y + ROW4_PULL_DY
ROW4_PULL_X, ROW4_PULL_Z = 701.53, -9.19
ROW4_PULL_DY = 173.68 - 178.90          # block_place_only.py의 PULL_Y - PLACE_Y (= -5.22)
ROW4_PUSH_MAX_DIST = 100.0              # 4줄 -X 밀기 최대 거리 [mm] (only의 PULL_DX 100mm)

LIFT_DZ = 50.0          # 놓은 뒤 들어올릴 높이 [mm]
SHIFT_DX = 60.0         # 오므린 뒤 X로 이동할 거리 [mm]
PUSH_DOWN_DZ = 30.0     # 밀기 전에 (들어올린 높이에서) 내릴 거리 [mm] -> Z = PLACE_Z + LIFT_DZ - 30
APPROACH_DZ = 50.0      # 잡기/놓기 전에 위에서 접근하는 높이 [mm]

VEL, ACC = 100, 75               # 일반 이동
DOWN_VEL, DOWN_ACC = 20, 10     # 하강 (느리게)

# ---------- 하강 순응제어 (바닥에 박혀서 안전정지 걸리는 것 방지) ----------
# 목표 Z + COMPLY_DZ 까지는 위치제어로 정확히 내려가고, 마지막 구간만 순응제어
COMPLY_DZ = 15.0                # 순응제어로 내려갈 마지막 구간 [mm]
# 강성 [N/m, N/m, N/m, Nm/rad x3]: Z만 부드럽게 -> 바닥에 닿으면 스프링처럼 밀려남
DOWN_STX = [3000, 3000, 1000, 200, 200, 200]
DOWN_CONTACT_FZ = 8.0           # 하강 후 |Fz|가 이 이상이면 바닥/블록에 닿은 것 [N]
Z_TOL = 0.5                     # 목표 Z와 이 이상 차이나고 접촉 없으면 위치제어로 마저 내림 [mm]

# ---------- 벽까지 밀기 (순응제어 + 접촉 감지 정지) ----------
PUSH_VEL, PUSH_ACC = 5, 5       # 밀기 속도 [mm/s] (천천히)
PUSH_STIFFNESS = 200            # 밀기 축 강성 [N/m] (낮을수록 벽에 닿을 때 부드러움)
PUSH_CONTACT_FORCE = 4       # 밀기 축 반력이 시작 대비 이만큼 변하면 벽 접촉으로 판단 [N]
PUSH_MAX_DIST = 60.0           # 최대 밀기 거리 [mm] (이만큼 가도 접촉 없으면 중단)
BACKOFF = 3.0                  # 밀고 나서 벽 반대방향으로 떨어질 거리 (그 다음 상승) [mm]
PUSH_TIMEOUT = 20.0             # 최대 밀기 시간 [s]

# ---------- 툴 / TCP (티치펜던트에 등록된 이름과 같아야 함) ----------
TOOL_NAME = "Tool Weight"
TCP_NAME = "GripperDA_v1"

# ---------- 그리퍼 디지털 출력 ----------
DO_GRIP = 1     # 오므리기(잡기)
DO_OPEN = 3     # 벌리기


def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node("block_place_rows", namespace=ROBOT_ID)
    DR_init.__dsr__node = node

    try:
        from DSR_ROBOT2 import (
            movel, amovel, wait, check_motion,
            get_current_posx, get_tool_force,
            set_digital_output,
            set_robot_mode, set_tool, set_tcp,
            ROBOT_MODE_MANUAL, ROBOT_MODE_AUTONOMOUS,
            set_ref_coord, task_compliance_ctrl, release_compliance_ctrl,
            DR_BASE, DR_MV_MOD_ABS, DR_QSTOP,
            ON, OFF,
        )
        from DR_common2 import posx
        from dsr_msgs2.srv import MoveStop
    except ImportError as e:
        node.get_logger().error(f"DSR_ROBOT2 import 실패: {e}")
        rclpy.shutdown()
        return

    log = node.get_logger()

    # 브링업이 모드를 자동으로 바꾸므로: 수동 -> 툴/TCP 설정 -> 자동
    set_robot_mode(ROBOT_MODE_MANUAL)
    set_tool(TOOL_NAME)
    set_tcp(TCP_NAME)
    set_robot_mode(ROBOT_MODE_AUTONOMOUS)
    wait(0.5)
    log.info("Robot mode -> AUTONOMOUS")

    # 현재 자세(Rx, Ry, Rz) 유지
    current_pos, _ = get_current_posx(ref=DR_BASE)
    RX, RY, RZ = current_pos[3], current_pos[4], current_pos[5]
    log.info(f"현재 위치: {[round(v, 2) for v in current_pos]}")

    # ===================================== 2. 그리퍼 =====================================
    def grip():
        log.info("오므리기 (DO1)")
        set_digital_output(DO_OPEN, OFF)
        set_digital_output(DO_GRIP, ON)
        wait(1.0)

    def release():
        log.info("벌리기 (DO3)")
        set_digital_output(DO_GRIP, OFF)
        set_digital_output(DO_OPEN, ON)
        wait(1.0)

    # ===================================== 3. 이동 =====================================
    def move(x, y, z, vel=VEL, acc=ACC):
        log.info(f"이동 -> ({x:.2f}, {y:.2f}, {z:.2f})")
        movel(posx(x, y, z, RX, RY, RZ), vel=vel, acc=acc,
              ref=DR_BASE, mod=DR_MV_MOD_ABS)

    def move_down(x, y, z):
        """
        1) 목표 Z + COMPLY_DZ 까지 위치제어로 하강 (정확)
        2) 마지막 구간만 순응제어로 하강 (바닥에 닿아도 Z가 부드럽게 밀림)
        3) 접촉이 없는데 목표에 못 미쳤으면 위치제어로 목표 Z까지 마저 하강
        """
        move(x, y, z + COMPLY_DZ, DOWN_VEL, DOWN_ACC)

        log.info(f"순응 하강 -> ({x:.2f}, {y:.2f}, {z:.2f})")
        set_ref_coord(DR_BASE)
        task_compliance_ctrl(stx=DOWN_STX)
        try:
            movel(posx(x, y, z, RX, RY, RZ), vel=DOWN_VEL, acc=DOWN_ACC,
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
            move(x, y, z, DOWN_VEL, DOWN_ACC)

    # ===================================== 4. 벽까지 밀기 (순응제어 + 접촉 감지 정지) =====================================
    # 컨트롤러 서비스 이름 = <namespace>/dsr_controller2/motion/move_stop (dsr_controller2.cpp svc_prefix_)
    stop_cli = node.create_client(MoveStop, "dsr_controller2/motion/move_stop")
    if not stop_cli.wait_for_service(timeout_sec=10.0):
        log.error("motion/move_stop 서비스를 찾지 못함 -> 벽 접촉 정지가 안 되므로 종료")
        node.destroy_node()
        rclpy.shutdown()
        return

    def move_stop():
        req = MoveStop.Request()
        req.stop_mode = DR_QSTOP
        future = stop_cli.call_async(req)
        rclpy.spin_until_future_complete(node, future, timeout_sec=2.0)
        if not future.done():
            log.error("move_stop 응답 없음 (정지 안 됐을 수 있음)")

    def push_until_wall(axis, sign, label, max_dist=PUSH_MAX_DIST):
        """
        순응제어(밀기 축만 부드럽게) 켠 상태로 axis 방향(sign=+1/-1)으로 천천히 이동,
        그 축 반력이 (시작 기준 대비) PUSH_CONTACT_FORCE 이상 변하면 즉시 정지.
        axis: 0=X, 1=Y
        """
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
        base_f = f0[axis] if f0 != -1 else 0.0          # 툴 무게 오차 등 기준값 보정

        log.info(f"{label} 밀기 시작 ({'XY'[axis]}={start[axis]:.2f}, 기준 F={base_f:.2f} N)")
        amovel(posx(*target), vel=PUSH_VEL, acc=PUSH_ACC, ref=DR_BASE, mod=DR_MV_MOD_ABS)

        hit = None
        t0 = time.monotonic()
        try:
            while True:
                force = get_tool_force(DR_BASE)
                df = (force[axis] - base_f) if force != -1 else 0.0

                if abs(df) >= PUSH_CONTACT_FORCE:
                    move_stop()
                    pos, _ = get_current_posx(ref=DR_BASE)
                    hit = pos[axis]
                    log.info(f"벽 접촉 감지: dF={df:.2f} N, {'XY'[axis]}={hit:.2f}")
                    break

                if check_motion() == 0:                  # 최대 거리까지 갔는데 접촉 없음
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

    # ===================================== 5. 블록 1개 (block_place.py와 같은 동작) =====================================
    def place_one(place_x, place_y, shift_dy):
        # (1) 블록 잡기
        move(PICK_X, PICK_Y, PICK_Z + APPROACH_DZ)
        release()       # 이전 블록 밀 때 오므린 상태이므로, 내려가기 전에 반드시 벌림 (안 하면 블록에 박음)
        move_down(PICK_X, PICK_Y, PICK_Z)
        grip()
        move(PICK_X, PICK_Y, PICK_Z + APPROACH_DZ)

        # (2) 블록 놓기
        move(place_x, place_y, PLACE_Z + APPROACH_DZ)
        move_down(place_x, place_y, PLACE_Z)
        release()

        push_z = PLACE_Z + LIFT_DZ - PUSH_DOWN_DZ
        lift_z = PLACE_Z + LIFT_DZ

        # (3) 들고 -> 오므리고 -> +X 쪽으로 이동 -> 내림 -> -X로 벽(앞줄 블록)까지 밀기
        move(place_x, place_y, lift_z, DOWN_VEL, DOWN_ACC)
        grip()
        move(place_x + SHIFT_DX, place_y, lift_z)
        move_down(place_x + SHIFT_DX, place_y, push_z)
        hit_x = push_until_wall(axis=0, sign=-1, label="-X")

        # 밀고 나서 +X로 BACKOFF 만큼 떨어진 뒤 상승
        pos, _ = get_current_posx(ref=DR_BASE)
        move(pos[0] + BACKOFF, pos[1], pos[2], DOWN_VEL, DOWN_ACC)
        move(pos[0] + BACKOFF, pos[1], lift_z, DOWN_VEL, DOWN_ACC)

        hit_y = None
        if shift_dy is not None:
            # (4) -Y 쪽으로 이동 -> 내림 -> +Y로 벽까지 밀기
            move(place_x, place_y - shift_dy, lift_z)
            move_down(place_x, place_y - shift_dy, push_z)
            hit_y = push_until_wall(axis=1, sign=+1, label="+Y")

            # (5) 밀고 나서 -Y로 BACKOFF 만큼 떨어진 뒤 상승
            pos, _ = get_current_posx(ref=DR_BASE)
            move(pos[0], pos[1] - BACKOFF, pos[2], DOWN_VEL, DOWN_ACC)
            move(pos[0], pos[1] - BACKOFF, lift_z, DOWN_VEL, DOWN_ACC)

        return hit_x, hit_y

    # ===================================== 5-1. 4줄 블록 1개 (block_place_only.py 위치 + X 밀기) =====================================
    def place_one_row4(place_x, place_y):
        # (1) 블록 잡기
        move(PICK_X, PICK_Y, PICK_Z + APPROACH_DZ)
        release()
        move_down(PICK_X, PICK_Y, PICK_Z)
        grip()
        move(PICK_X, PICK_Y, PICK_Z + APPROACH_DZ, DOWN_VEL, DOWN_ACC)

        # (2) 블록 놓기 (높이 -28.96)
        move(place_x, place_y, ROW4_PLACE_Z + APPROACH_DZ)
        move_down(place_x, place_y, ROW4_PLACE_Z)
        release()
        move(place_x, place_y, ROW4_PLACE_Z + APPROACH_DZ, DOWN_VEL, DOWN_ACC)

        # (3) 오므리고 -> 벽 뒤 위치 위 -> 하강(위치제어, only와 같음) -> -X로 앞줄 블록까지 밀기
        pull_y = place_y + ROW4_PULL_DY
        grip()
        move(ROW4_PULL_X, pull_y, ROW4_PULL_Z + APPROACH_DZ)
        move(ROW4_PULL_X, pull_y, ROW4_PULL_Z, DOWN_VEL, DOWN_ACC)
        hit_x = push_until_wall(axis=0, sign=-1, label="4줄 -X", max_dist=ROW4_PUSH_MAX_DIST)

        # 밀고 나서 +X로 BACKOFF 만큼 떨어진 뒤 상승
        pos, _ = get_current_posx(ref=DR_BASE)
        move(pos[0] + BACKOFF, pos[1], pos[2], DOWN_VEL, DOWN_ACC)
        move(pos[0] + BACKOFF, pos[1], ROW4_PULL_Z + APPROACH_DZ, DOWN_VEL, DOWN_ACC)
        return hit_x

    # ===================================== 6. 작업 (줄 x 칸 반복) =====================================
    results = []
    try:
        release()                                               # 시작 전 벌림

        for r in range(NUM_ROWS):
            for c, (y1, shift_dy) in enumerate(ROW1):
                place_x = ROW1_X + r * ROW_DX
                place_y = y1
                tag = f"{r + 1}줄 {c + 1}번"

                log.info(f"===== {tag}: 놓는 위치 ({place_x:.2f}, {place_y:.2f}, {PLACE_Z:.2f}) =====")

                push_y = shift_dy is not None
                hit_x, hit_y = place_one(place_x, place_y, shift_dy)
                results.append((tag, hit_x, hit_y, push_y))

                if hit_x is None or (push_y and hit_y is None):
                    log.error(f"{tag}: 벽/블록에 닿지 않은 밀기가 있음 (위 로그 확인)")

        # 4줄: block_place_only.py 위치/높이, X만 밀기
        if DO_ROW4:
            for c, (place_x, place_y) in enumerate(ROW4):
                tag = f"4줄 {c + 1}번"
                log.info(f"===== {tag}: 놓는 위치 ({place_x:.2f}, {place_y:.2f}, {ROW4_PLACE_Z:.2f}) =====")
                hit_x = place_one_row4(place_x, place_y)
                results.append((tag, hit_x, None, False))
                if hit_x is None:
                    log.error(f"{tag}: 블록에 닿지 않음 (위 로그 확인)")

        log.info("===== 완료 =====")
        for tag, hx, hy, py in results:
            log.info(f"{tag}: X접촉={hx}" + (f", Y접촉={hy}" if py else ", Y밀기 없음"))

    except KeyboardInterrupt:
        log.info("Program Stopped")
    except Exception as e:
        log.error(f"작업 중 오류: {e}")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
