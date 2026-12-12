"""스크래퍼 집기 시험: 벌림 → 집는 위치 → [다묾 → 들어 올림 → 다시 내려놓음 → 벌림 → 올림] × repeat(3).
그리퍼: 다묾 DO1, 벌림 DO3 (TP 에 설정한 벌림 폭).

이동은 전부 직선(movel)이고 위치 사이는 수직 올림 → 수평 → 수직 내림. 대각선으로 내려가지 않는다.
  시작: 지금 위치에서 수직으로 travel_z 까지 올림 → 수평으로 집는 위치 위 → 수직으로 접근 높이까지
  집기: 접근 높이에서 down_vel 로 수직 하강 → 다묾 → 수직으로 lift_dz 만큼 들어 올림
  넣기: 수직으로 다시 내려 놓음 → 벌림 → 수직으로 접근 높이까지 올림

집는 위치 (TP, BASE, 2026-12-12, 스크래퍼를 잡은 자세):
  X 509.96 Y -226.99 Z 7.50 / A 171.80 B 179.02 C 172.32
  (J -24.11 28.97 63.31 -0.06 88.66 -24.04)

실행 (실물):
  python3 ~/ws_cobot_pjt/c-1/ws_cobot1/install/paving_scraper/lib/python3.12/site-packages/paving_scraper/scraper_pick.py
"""
import math

import rclpy
import DR_init

ROBOT_ID = "dsr01"
ROBOT_MODEL = "m0609"
DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL

PARAMS = {
    "pick_x": 509.96, "pick_y": -226.99, "pick_z": 7.50,     # 스크래퍼를 잡은 자세 (TP 사진)
    "pick_a": 171.80, "pick_b": 179.02, "pick_c": 172.32,
    "approach_dz": 100.0,    # 접근 높이 = pick_z + approach_dz. 여기서부터 수직으로 천천히 내려감
    "lift_dz": 100.0,        # 집은 뒤 들어 올리는 높이 (pick_z 기준)
    "travel_z": 200.0,       # 시작할 때 수평 이동 높이 (지금 위치가 더 높으면 그 높이)
    "move_vel": 60.0,        # 수평 이동·접근 높이까지 mm/s
    "down_vel": 10.0,        # 집으러 내려가기·들어 올리기·내려놓기 mm/s
    "grip_settle": 1.5,      # 그리퍼 열고 닫은 뒤 기다리는 시간 s
    "hold_time": 2.0,        # 들어 올린 채 기다리는 시간 s
    "close_do": 1,           # 다무는 디지털 출력 번호 (DO1)
    "open_do": 3,            # 벌리는 디지털 출력 번호 (DO3: TP 에 설정한 벌림 폭)
    "repeat": 3,             # 집기 → 들어 올림 → 내려놓기 반복 횟수
}


def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node("scraper_pick", namespace=ROBOT_ID)
    DR_init.__dsr__node = node
    log = node.get_logger()
    p = {k: node.declare_parameter(k, v).value for k, v in PARAMS.items()}

    try:
        import DSR_ROBOT2
        from DSR_ROBOT2 import (
            movel, wait, get_current_posx, set_digital_output, DR_BASE, DR_MV_MOD_ABS,
        )
        from DR_common2 import posx
    except ImportError as e:
        log.error(f"DSR_ROBOT2 import 실패: {e}")
        return

    # 서비스가 발견되기 전에 부르면 요청이 사라져 영원히 기다린다 → 먼저 기다린다
    need = ["movel", "get_current_posx", "set_digital_output"]
    log.info("로봇 컨트롤러 서비스 기다리는 중 (안 뜨면 bringup·dson·도메인 확인)")
    missing = [n for n in need if not getattr(DSR_ROBOT2, "_ros2_" + n).wait_for_service(timeout_sec=10.0)]
    if missing:
        log.error(f"로봇 컨트롤러 서비스를 찾지 못했습니다: {missing}")
        node.destroy_node(); rclpy.shutdown(); return

    r = [p["pick_a"], p["pick_b"], p["pick_c"]]
    x, y, z = p["pick_x"], p["pick_y"], p["pick_z"]
    z_app = z + p["approach_dz"]
    z_lift = z + p["lift_dz"]

    def line(pos, vel, what):
        """직선 이동. 거부되면(-1) 바로 멈춘다."""
        log.info(f"{what} → X {pos[0]:.1f} Y {pos[1]:.1f} Z {pos[2]:.1f} ({vel:.0f} mm/s)")
        if movel(posx(list(pos)), vel=vel, acc=vel * 2, ref=DR_BASE, mod=DR_MV_MOD_ABS) != 0:
            raise RuntimeError(f"직선 이동 거부: {[round(v, 1) for v in pos]} (특이점·작업 범위 확인)")

    def gripper(close):
        # 다묾 = close_do ON, 벌림 = open_do ON (나머지 그리퍼 출력 DO1~3 은 끔)
        on = int(p["close_do"] if close else p["open_do"])
        log.info(f"그리퍼 {'다묾' if close else '벌림'} (DO{on})")
        for d in (1, 2, 3):
            set_digital_output(d, 0)
        set_digital_output(on, 1)
        wait(p["grip_settle"])

    try:
        c = list(get_current_posx(DR_BASE)[0])
        zt = max(c[2], z_app, p["travel_z"])
        if zt - c[2] > 1.0:
            line([c[0], c[1], zt, c[3], c[4], c[5]], p["move_vel"], "1. 수직으로 올림")
        if math.dist(c[:2], [x, y]) > 1.0 or any(abs(a - b) > 0.5 for a, b in zip(c[3:], r)):
            line([x, y, zt, *r], p["move_vel"], "2. 수평으로 집는 위치 위")
        gripper(False)
        if zt - z_app > 1.0:
            line([x, y, z_app, *r], p["move_vel"], "3. 수직으로 접근 높이")
        n = int(p["repeat"])
        for k in range(1, n + 1):
            log.info(f"--- {k}/{n}번째 ---")
            line([x, y, z, *r], p["down_vel"], "4. 수직으로 천천히 내려감")
            gripper(True)
            line([x, y, z_lift, *r], p["down_vel"], "5. 집고 들어 올림")
            wait(p["hold_time"])
            line([x, y, z, *r], p["down_vel"], "6. 다시 내려놓음")
            gripper(False)
            line([x, y, z_app, *r], p["down_vel"], "7. 벌린 채 올림")
        log.info(f"결과: 완료 ({n}번)")
    except KeyboardInterrupt:
        log.warning("결과: 사용자 중단")
    except Exception as e:
        log.error(f"결과: 정지 ({e})")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
