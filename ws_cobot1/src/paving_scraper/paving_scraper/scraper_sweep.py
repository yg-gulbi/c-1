"""스크래퍼 집기 → 슥삭 왕복 round_trips(4)번 → 제자리에 내려놓기.

이동은 전부 직선(movel, 끝날 때까지 기다림). 위치 사이는 수직 올림 → 수평 → 수직 내림, 대각선으로 내려가지 않는다.
  1. 집기: 집는 위치 위로 (ㄷ자) → 벌림(DO3) → down_vel 로 내려감 → 다묾(DO1) → 들어 올림
  2. 슥 시작점 위로 (ㄷ자) → 작업 높이까지 수직으로 내려감 (land_vel)
  3. 슥: X 만 바뀌며 stroke_vel 로 끔 (start_x → end_x)
  4. 끝에서 수직으로 들어 올림 → 다시 수직으로 내림 (stroke_vel)
  5. 삭: 반대로 끔 (end_x → start_x)
  6. 수직으로 들어 올림 → 집는 위치 위로 (ㄷ자) → 내려놓음 → 벌림 → 올림

좌표 (TP, BASE, 2026-12-12). 시작할 때 TCP 를 "GripperDA_v1" 로 설정 시도 (실패하면 경고 후 진행).
  Z 는 실물로 맞춘 값 (TP 에 켜진 GripperDA_v1 기준): 집기 75.50, 놓기 75.50, 작업 82.00
  집기   X 509.96 Y -226.99 Z 7.50  / A 171.80 B 179.02 C 172.32
  슥 시작 X 656.67 Y -120.70 Z 10.34 / A 8.50 B -179.03 C 8.79   (IMG_0082: X·Y·Z·자세)
  슥 끝   X 354.06                                               (IMG_0083: X 만 씀)

실행 (실물):
  python3 ~/ws_cobot_pjt/c-1/ws_cobot1/install/paving_scraper/lib/python3.12/site-packages/paving_scraper/scraper_sweep.py
"""
import math

import rclpy
import DR_init

ROBOT_ID = "dsr01"
ROBOT_MODEL = "m0609"
DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL

PARAMS = {
    # 집기 (scraper_pick.py 와 같은 값)
    "pick_x": 509.96, "pick_y": -226.99, "pick_z": 75.50,   # TP 7.50 + 65 = 72.5 → +3 (GripperDA_v1)
    "pick_a": 171.80, "pick_b": 179.02, "pick_c": 172.32,
    # 슥삭: 시작점은 X·Y·Z·자세 모두, 끝은 X 만
    "start_x": 656.67, "start_y": -117.70, "work_z": 82.0,   # Y: TP -120.70 + 3. Z: TP 10.34 + 65 = 75.34 → 77 → 80 → 85 → 82
    "work_a": 8.50, "work_b": -179.03, "work_c": 8.79,
    "end_x": 354.06,
    "approach_dz": 100.0,    # 접근·들어 올리는 높이 (각 위치 Z 기준)
    "travel_z": 200.0,       # 위치 사이 수평 이동 높이 (지금 위치가 더 높으면 그 높이)
    "move_vel": 60.0,        # 수평 이동·접근 높이까지 mm/s
    "down_vel": 10.0,        # 집기·내려놓기에서 내려가고 올리는 속도 mm/s
    "land_vel": 60.0,        # 슥 시작점에서 작업 높이까지 내려가는 속도 mm/s (처음 한 번)
    "stroke_vel": 3.0,       # 슥·삭 끄는 속도 mm/s
    "lift_vel": 10.0,        # 양 끝에서 들어 올리고 다시 내리기, 마지막 들기 mm/s
    "round_trips": 4,        # 슥삭 왕복 횟수
    "lift_at_end": True,     # 양 끝에서 들어 올렸다가 다시 내리고 반대로 끔
    "grip_settle": 1.5,      # 그리퍼 열고 닫은 뒤 기다리는 시간 s
    "close_do": 1,           # 다무는 디지털 출력 (DO1)
    "open_do": 3,            # 벌리는 디지털 출력 (DO3)
    "tcp": "GripperDA_v1",   # 이 TCP 로 설정 시도 (실패하면 경고 후 TP 의 TCP 로 진행)
    "place_dz": 0.0,         # 내려놓을 때 집은 높이보다 이만큼 위에서 놓음 mm (집기를 75.5 로 올려 놓기도 75.5 그대로)
    "put_back": True,        # 끝나고 스크래퍼를 집은 자리에 내려놓음
}


def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node("scraper_sweep", namespace=ROBOT_ID)
    DR_init.__dsr__node = node
    log = node.get_logger()
    p = {k: node.declare_parameter(k, v).value for k, v in PARAMS.items()}

    try:
        import DSR_ROBOT2
        from DSR_ROBOT2 import (
            movel, wait, get_current_posx, set_digital_output, set_tcp, get_tcp, DR_BASE, DR_MV_MOD_ABS,
        )
        from DR_common2 import posx
    except ImportError as e:
        log.error(f"DSR_ROBOT2 import 실패: {e}")
        return

    # 서비스가 발견되기 전에 부르면 요청이 사라져 영원히 기다린다 → 먼저 기다린다
    need = ["movel", "get_current_posx", "set_digital_output", "set_current_tcp", "get_current_tcp"]
    log.info("로봇 컨트롤러 서비스 기다리는 중 (안 뜨면 bringup·dson·도메인 확인)")
    missing = [n for n in need if not getattr(DSR_ROBOT2, "_ros2_" + n).wait_for_service(timeout_sec=10.0)]
    if missing:
        log.error(f"로봇 컨트롤러 서비스를 찾지 못했습니다: {missing}")
        node.destroy_node(); rclpy.shutdown(); return

    # 좌표는 이 TCP 기준. 설정이 안 되면 높이가 어긋나므로 움직이지 않고 멈춘다
    # Z 를 65 올려 둬서, 설정이 실패해 다른 TCP 로 돌아도 위로 뜨는 쪽이라 멈추지 않고 경고만 한다
    if set_tcp(p["tcp"]) != 0:
        log.warning(f"TCP '{p['tcp']}' 설정 실패 → TP 에 켜진 TCP 로 진행 (지금 TCP '{get_tcp()}')")
    log.info(f"TCP: {get_tcp()}")

    pr = [p["pick_a"], p["pick_b"], p["pick_c"]]
    wr = [p["work_a"], p["work_b"], p["work_c"]]
    px, py, pz = p["pick_x"], p["pick_y"], p["pick_z"]
    sx, sy, wz, ex = p["start_x"], p["start_y"], p["work_z"], p["end_x"]
    dz = p["approach_dz"]

    def line(pos, vel, what):
        """직선 이동, 도착할 때까지 기다림. 거부되면(-1) 바로 멈춘다."""
        log.info(f"{what} → X {pos[0]:.1f} Y {pos[1]:.1f} Z {pos[2]:.1f} ({vel:.0f} mm/s)")
        if movel(posx(list(pos)), vel=vel, acc=vel * 2, ref=DR_BASE, mod=DR_MV_MOD_ABS) != 0:
            raise RuntimeError(f"직선 이동 거부: {[round(v, 1) for v in pos]} (특이점·작업 범위 확인)")

    def go_u(target, what):
        """ㄷ자: 수직으로 올림 → 수평 Y → 수평 X → 수직으로 내림 (target 은 접근 높이). 위에서 봐도 대각선 없음."""
        c = list(get_current_posx(DR_BASE)[0])
        t = list(target)
        zt = max(c[2], t[2], p["travel_z"])
        if zt - c[2] > 1.0:
            line([c[0], c[1], zt, c[3], c[4], c[5]], p["move_vel"], f"{what}: 수직으로 올림")
        if abs(t[1] - c[1]) > 1.0:          # 수평도 축별로: Y 먼저 (자세도 이때 맞춤)
            line([c[0], t[1], zt, *t[3:]], p["move_vel"], f"{what}: 수평 Y 이동")
        if abs(t[0] - c[0]) > 1.0 or any(abs(a - b) > 0.5 for a, b in zip(c[3:], t[3:])):
            line([t[0], t[1], zt, *t[3:]], p["move_vel"], f"{what}: 수평 X 이동")
        if zt - t[2] > 1.0:
            line(t, p["move_vel"], f"{what}: 수직으로 내림")

    def gripper(close):
        on = int(p["close_do"] if close else p["open_do"])
        log.info(f"그리퍼 {'다묾' if close else '벌림'} (DO{on})")
        for d in (1, 2, 3):
            set_digital_output(d, 0)
        set_digital_output(on, 1)
        wait(p["grip_settle"])

    held = False
    try:
        # 1. 집기
        go_u([px, py, pz + dz, *pr], "1. 집는 위치 위로")
        gripper(False)
        line([px, py, pz, *pr], p["down_vel"], "1. 집으러 내려감")
        gripper(True); held = True
        line([px, py, pz + dz, *pr], p["down_vel"], "1. 집고 들어 올림")

        # 2. 슥 시작점으로
        go_u([sx, sy, wz + dz, *wr], "2. 슥 시작점 위로")
        line([sx, sy, wz, *wr], p["land_vel"], "2. 작업 높이로 내림")

        # 3~5. 슥 → (끝에서 들었다 내림) → 삭
        n = int(p["round_trips"])
        for k in range(1, n + 1):
            tag = f"[{k}/{n}]"
            line([ex, sy, wz, *wr], p["stroke_vel"], f"3. {tag} 슥")
            if p["lift_at_end"]:
                line([ex, sy, wz + dz, *wr], p["lift_vel"], f"4. {tag} 끝에서 들어 올림")
                line([ex, sy, wz, *wr], p["lift_vel"], f"4. {tag} 다시 내림")
            line([sx, sy, wz, *wr], p["stroke_vel"], f"5. {tag} 삭")
            if p["lift_at_end"] and k < n:     # 다음 왕복 전에 시작점에서도 들었다 내림
                line([sx, sy, wz + dz, *wr], p["lift_vel"], f"5. {tag} 시작점에서 들어 올림")
                line([sx, sy, wz, *wr], p["lift_vel"], f"5. {tag} 다시 내림")
        line([sx, sy, wz + dz, *wr], p["lift_vel"], "6. 들어 올림")

        # 6. 제자리에 내려놓기
        if p["put_back"]:
            go_u([px, py, pz + dz, *pr], "6. 집는 위치 위로")
            line([px, py, pz + p["place_dz"], *pr], p["down_vel"], "6. 내려놓음")
            gripper(False); held = False
            line([px, py, pz + dz, *pr], p["down_vel"], "6. 벌린 채 올림")
        log.info("결과: 완료")
    except KeyboardInterrupt:
        log.warning(f"결과: 사용자 중단 (스크래퍼 {'잡고 있음' if held else '안 잡음'})")
    except Exception as e:
        log.error(f"결과: 정지 ({e}) (스크래퍼 {'잡고 있음' if held else '안 잡음'})")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
