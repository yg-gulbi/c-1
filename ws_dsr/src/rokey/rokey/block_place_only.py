#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
보도블럭 1개 픽앤플레이스 (놓기만, 밀기 없음) - 고정 좌표, 비전 없음
Doosan M0609 + RG2, ROS2 Jazzy (DSR_ROBOT2)

순서:
  * 모든 하강은 마지막 구간만 순응제어(Z 부드럽게) 상태로 진행
  1) 블록 초기위치 위 -> 하강 -> 잡기(DO1) -> 상승
  2) 놓을 위치 위 -> 하강 -> 벌려서 놓기(DO3) -> 상승
  3) 오므리기(DO1) -> PULL 위치 위 -> 하강 -> X -10mm 당기기 -> 상승 (위치제어, 순응 없음)

실행:
  ros2 launch m0609_rg2_bringup bringup.launch.py mode:=real host:=192.168.1.100
  ros2 run rokey block_place_only
"""
import rclpy
import DR_init

# ===================================== 0. 로봇 설정 =====================================
ROBOT_ID = "dsr01"
ROBOT_MODEL = "m0609"

DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL

# ===================================== 1. 좌표 (베이스 기준, mm) =====================================
PICK_X, PICK_Y, PICK_Z = 221.06, 63.26, -31.68      # 블록 초기위치 (잡는 높이)
PLACE_X, PLACE_Y, PLACE_Z = 628.40, 178.90, -28.96  # 놓는 위치
PULL_X, PULL_Y, PULL_Z = 701.53, 173.68, -9.19      # 놓은 뒤 오므리고 가서 설 위치
PULL_DX = -100.0                                     # 거기서 X로 당길 거리 [mm] (위치제어, 순응 없음)

APPROACH_DZ = 50.0      # 잡기/놓기 전후로 위에서 접근/상승하는 높이 [mm]

VEL, ACC = 60, 30               # 일반 이동
DOWN_VEL, DOWN_ACC = 20, 10     # 하강/상승 (느리게)

# ---------- 하강 순응제어 (바닥에 박혀서 안전정지 걸리는 것 방지) ----------
# 목표 Z + COMPLY_DZ 까지는 위치제어로 정확히 내려가고, 마지막 구간만 순응제어
COMPLY_DZ = 15.0                # 순응제어로 내려갈 마지막 구간 [mm]
# 강성 [N/m, N/m, N/m, Nm/rad x3]: Z만 부드럽게 -> 바닥에 닿으면 스프링처럼 밀려남
DOWN_STX = [3000, 3000, 1000, 200, 200, 200]
DOWN_CONTACT_FZ = 8.0           # 하강 후 |Fz|가 이 이상이면 바닥/블록에 닿은 것 [N]
Z_TOL = 0.5                     # 목표 Z와 이 이상 차이나고 접촉 없으면 위치제어로 마저 내림 [mm]

# ---------- 툴 / TCP (티치펜던트에 등록된 이름과 같아야 함) ----------
TOOL_NAME = "Tool Weight"
TCP_NAME = "GripperDA_v1"

# ---------- 그리퍼 디지털 출력 ----------
DO_GRIP = 1     # 오므리기(잡기)
DO_OPEN = 3     # 벌리기


def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node("block_place_only", namespace=ROBOT_ID)
    DR_init.__dsr__node = node

    try:
        from DSR_ROBOT2 import (
            movel, wait,
            get_current_posx, get_tool_force,
            set_digital_output,
            set_robot_mode, set_tool, set_tcp,
            ROBOT_MODE_MANUAL, ROBOT_MODE_AUTONOMOUS,
            set_ref_coord, task_compliance_ctrl, release_compliance_ctrl,
            DR_BASE, DR_MV_MOD_ABS,
            ON, OFF,
        )
        from DR_common2 import posx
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

    # ===================================== 4. 작업 =====================================
    try:
        release()                                               # 시작 전 벌림

        # (1) 블록 잡기
        move(PICK_X, PICK_Y, PICK_Z + APPROACH_DZ)
        move_down(PICK_X, PICK_Y, PICK_Z)
        grip()
        move(PICK_X, PICK_Y, PICK_Z + APPROACH_DZ, DOWN_VEL, DOWN_ACC)

        # (2) 블록 놓기
        move(PLACE_X, PLACE_Y, PLACE_Z + APPROACH_DZ)
        move_down(PLACE_X, PLACE_Y, PLACE_Z)
        release()
        move(PLACE_X, PLACE_Y, PLACE_Z + APPROACH_DZ, DOWN_VEL, DOWN_ACC)

        # (3) 오므리고 -> PULL 위치 위 -> 하강 -> X로 당기기 (모두 위치제어, 순응 없음)
        grip()
        move(PULL_X, PULL_Y, PULL_Z + APPROACH_DZ)
        move(PULL_X, PULL_Y, PULL_Z, DOWN_VEL, DOWN_ACC)
        move(PULL_X + PULL_DX, PULL_Y, PULL_Z, DOWN_VEL, DOWN_ACC)
        move(PULL_X + PULL_DX, PULL_Y, PULL_Z + APPROACH_DZ, DOWN_VEL, DOWN_ACC)

        log.info("블록 놓기 + 당기기 완료")

    except KeyboardInterrupt:
        log.info("Program Stopped")
    except Exception as e:
        log.error(f"작업 중 오류: {e}")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
