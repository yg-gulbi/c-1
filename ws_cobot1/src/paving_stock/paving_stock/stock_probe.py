"""적재대 재고 확인 — 노션 P1 stock.

실물 확인 (2026-12-11): 1번 칸에서 10 mm/s 하강 · 반력 2.0 N 멈춤으로 개수 측정 성공.
2~4번 칸 좌표는 아직 설계도 간격으로 계산한 값 (실물 TP 값으로 바꿀 것).

그리퍼를 다문 채 기둥 1 → 2 → 3 → 4 순서로 부드러운(순응) 상태로 천천히(probe_vel) 내려가다 윗면에 닿아 반력이 늘면
그 높이를 기록하고 바로 올라온다. 개수 = (닿은 높이 - 빈 바닥판 높이) / 블록 두께 를 반올림.
  - 닿지 않음 (제한 시간, 바닥판보다 더 내려감) → 그 기둥은 '측정 실패'. 0 개로 세지 않는다 (E01)
  - 높이가 블록 두께의 배수에서 많이 벗어남 / 최대 개수보다 높음 → '측정 실패'
순응 제어는 어떤 경우에도 finally 에서 해제한다.

관제 연동 (기본: 계속 떠서 요청을 기다림)
  요청  /paving/stock_request  std_msgs/String JSON  {"need": 12}            (need 생략 가능)
  결과  /paving/stock_count    std_msgs/String JSON  (transient_local, 기둥 하나 끝날 때마다 + 1초마다)
        {"state": "idle|measuring|done", "current": 측정 중 기둥(0부터, 없으면 -1),
         "rows": 2, "cols": 2, "counts": [3, null, ...], "heights": [바닥판 위 높이 mm], "tops_mm": [TCP Z],
         "failed": [...], "reasons": [...], "total": 6, "need": 12, "enough": false, "max_stack": 3, "seq": 1}
  측정 중에 온 요청은 무시한다.

실행
  ros2 run paving_stock stock_probe                                          # 관제 연동 (요청 대기)
  ros2 run paving_stock stock_probe --ros-args -p once:=true                 # 한 번 재고 끝
  ros2 run paving_stock stock_probe --ros-args -p once:=true -p slot_x:="[221.06]" -p slot_y:="[63.26]"   # 1번 칸만
  ros2 run paving_stock stock_probe --ros-args -p sim_counts:="[3,2,0,1]"    # 가상: 이 개수로 보고 움직임만 확인
"""
import json
import time

import rclpy
import DR_init
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String

ROBOT_ID = "dsr01"
ROBOT_MODEL = "m0609"
DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL

HOME_J = [0.0, 0.0, 90.0, 0.0, 90.0, 0.0]
REQ_TOPIC = "/paving/stock_request"
OUT_TOPIC = "/paving/stock_count"

PARAMS = {
    # 칸 중심 (BASE, mm). 1번은 실물 TP 값(2026-12-11, 확인됨), 2~4번은 「폼보드 젠가 적재대 v2」 칸 간격
    # (블록 긴 방향 = 로봇 Y 로 111 mm, 반대 방향 = 로봇 X 로 51 mm) 을 더한 임시값. 번호는 Y 증가 순서
    #   1 (X 221.06, Y 63.26) → 2 (Y +111) → 3 (X +51) → 4 (X +51, Y +111)
    "slot_x": [221.06, 221.06, 272.06, 272.06],
    "slot_y": [63.26, 174.26, 63.26, 174.26],
    "rows": 2, "cols": 2,    # 화면 배치
    # 그리퍼를 다물고 수직으로 댄 자세
    "rot_a": 170.91, "rot_b": 179.0, "rot_c": 171.66,
    # 높이 (TCP Z, mm). 실측(2026-12-11, TCP 변경 후 TP): 0 개 10.76 · 1 개 25.59 · 2 개 40.31 → 한 층 약 15
    "base_z": 10.76,         # 빈 바닥판(블록 0 개)에 닿는 높이
    "block_h": 15.0,         # 젠가 75×25×15 를 눕혀 쌓음
    "max_stack": 3,          # 기둥당 최대 개수
    "clear_dz": 15.0,        # 최대로 쌓인 윗면보다 이만큼 위에서 측정 하강 시작
    "post_h": 170.0,         # 바닥판 위 기둥(L자) 높이 (넉넉히). 칸 사이 이동 높이 = 기둥 위 safe_dz
    "safe_dz": 30.0,
    "tol_ratio": 0.3,        # 두께 배수에서 이 비율(0.3 × 15 = 4.5 mm) 넘게 벗어나면 측정 실패
    # 측정: 부드러운(순응) 상태로 probe_vel 로 천천히 내려가다, 내려가기 전보다 반력이 contact_force 넘게
    #     커지면 그 자리에서 멈추고 높이를 잰다 (알루미늄 측정의 힘 제어 하강 대신 속도 지정 하강)
    "probe_vel": 10.0,       # 내려가는 속도 mm/s
    "contact_force": 2.0,    # 이만큼(N) 반력이 늘면 닿음 → 바로 멈추고 올라옴
    "probe_stiff_z": 500.0,  # 내려갈 때 위아래 강성 N/m (낮을수록 닿을 때 부드러움, 2 N ≈ 4 mm 더 밀림)
    "probe_timeout": 15.0,   # 기둥 하나에 최대 시간 s
    "move_vel": 60.0,        # 칸 사이 이동 mm/s
    "down_vel": 40.0,        # 측정 시작 높이까지 내려가기 / 올라오기 mm/s
    "need": 0,               # once 일 때 필요한 블록 수 (0 이면 비교 안 함)
    "grip_close": True,      # 측정 전에 그리퍼 다물기
    "once": False,           # True: 한 번 재고 끝 / False: 요청을 기다림
    "sim_counts": [-1],      # 가상: [3,2,0,1] 처럼 주면 힘 대신 이 개수의 윗면 높이로 내려갔다 옴. -1 은 측정 실패 흉내
}


def count_from_top(top, p):
    """닿은 높이 → (개수, 실패 이유 또는 None)."""
    n_f = (top - p["base_z"]) / p["block_h"]
    n = round(n_f)
    if abs(n_f - n) > p["tol_ratio"] + 1e-9:
        return None, f"높이 {top:.1f} mm 가 블록 두께 배수에서 {abs(n_f - n) * p['block_h']:.1f} mm 벗어남"
    if n < 0:
        return None, f"바닥판보다 낮음 ({top:.1f} mm)"
    if n > p["max_stack"]:
        return None, f"최대 {p['max_stack']} 개보다 높음 ({top:.1f} mm)"
    return n, None


def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node("paving_stock", namespace=ROBOT_ID)
    DR_init.__dsr__node = node
    log = node.get_logger()
    p = {k: node.declare_parameter(k, v).value for k, v in PARAMS.items()}
    for k in ("max_stack", "need", "rows", "cols"):
        p[k] = int(p[k])
    sim = [int(v) for v in p["sim_counts"]] if list(p["sim_counts"]) != [-1] else None
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub = node.create_publisher(String, OUT_TOPIC, qos)

    xs, ys = list(p["slot_x"]), list(p["slot_y"])
    ns = len(xs)
    if len(ys) != ns or not xs:
        log.error("slot_x 와 slot_y 개수가 같아야 합니다"); return
    if sim is not None and len(sim) != ns:
        log.error(f"sim_counts 는 기둥 수({ns})만큼 주세요"); return
    if p["contact_force"] <= 0 or p["probe_vel"] <= 0:
        log.error("contact_force, probe_vel 은 0 보다 커야 합니다"); return

    try:
        import DSR_ROBOT2
        from DSR_ROBOT2 import (
            set_tool, set_tcp, set_singular_handling, set_digital_output, movej, movel, amovel,
            wait, get_current_posx, get_tool_force, check_motion,
            task_compliance_ctrl, release_compliance_ctrl,
            DR_BASE, DR_TOOL, DR_MV_MOD_ABS, DR_VAR_VEL, DR_SSTOP,
        )
        from DR_common2 import posx, posj
        from dsr_msgs2.srv import MoveStop
    except ImportError as e:
        log.error(f"DSR_ROBOT2 import 실패: {e}"); return

    # 서비스가 발견되기 전에 부르면 요청이 사라져 영원히 기다린다 → 쓰는 서비스를 모두 먼저 기다린다
    need_srv = ["set_current_tool", "set_current_tcp", "set_singularity_handling",
                "set_digital_output", "movej", "movel", "get_current_posx", "get_tool_force",
                "check_motion", "task_compliance_ctrl", "release_compliance_ctrl"]
    missing = [n for n in need_srv if not getattr(DSR_ROBOT2, "_ros2_" + n).wait_for_service(timeout_sec=10.0)]
    if missing:
        log.error(f"로봇 컨트롤러 서비스를 찾지 못했습니다: {missing} (rvir / rreal 실행 확인)")
        node.destroy_node(); rclpy.shutdown(); return
    # 정지 함수(stop)는 DSR_ROBOT2 에 없어서 컨트롤러 정지 서비스를 직접 부른다
    stop_cli = node.create_client(MoveStop, "dsr_controller2/motion/move_stop")
    if not stop_cli.wait_for_service(timeout_sec=10.0):
        log.error("motion/move_stop 서비스를 찾지 못했습니다")
        node.destroy_node(); rclpy.shutdown(); return

    if set_tool("Tool Weight") != 0:
        log.warning("Tool 'Tool Weight' 설정 실패 (가상 모드에서는 정상)")
    if set_tcp("GripperDA_v1") != 0:
        log.warning("TCP 'GripperDA_v1' 설정 실패 (실물이면 TCP 확인)")
    set_singular_handling(DR_VAR_VEL)

    top_max = p["base_z"] + p["max_stack"] * p["block_h"]
    z_start = top_max + p["clear_dz"]                       # 측정 하강 시작 높이
    z_safe = max(z_start, p["base_z"] + p["post_h"]) + p["safe_dz"]
    z_min = p["base_z"] - 0.4 * p["block_h"]                # 바닥판보다 이만큼 더 내려가면 실패
    rot = [p["rot_a"], p["rot_b"], p["rot_c"]]
    comp_on = {"v": False}                                  # 순응 제어 켜짐

    # 관제로 보내는 상태
    S = {"state": "idle", "current": -1, "rows": p["rows"], "cols": p["cols"], "counts": [None] * ns,
         "heights": [None] * ns, "tops_mm": [None] * ns, "failed": [False] * ns, "reasons": [None] * ns,
         "total": 0, "need": p["need"], "enough": None, "max_stack": p["max_stack"], "seq": 0,
         "sim": sim is not None, "msg": "요청 대기"}

    def publish():
        S["total"] = sum(c for c in S["counts"] if c is not None)
        S["enough"] = (S["total"] >= S["need"]) if S["need"] > 0 else None
        pub.publish(String(data=json.dumps(S, ensure_ascii=False)))

    def move(x, y, z, vel=None):
        v = vel or p["move_vel"]
        movel(posx([x, y, z, *rot]), vel=v, acc=v * 2, radius=0, ref=DR_BASE, mod=DR_MV_MOD_ABS)

    def stop_motion():
        fut = stop_cli.call_async(MoveStop.Request(stop_mode=DR_SSTOP))
        rclpy.spin_until_future_complete(node, fut, timeout_sec=2.0)

    def fz():
        f = get_tool_force(DR_TOOL)
        return f[2] if isinstance(f, list) else None

    def compliance_off():
        if comp_on["v"]:
            release_compliance_ctrl()
            comp_on["v"] = False

    def tap(i, x, y):
        """기둥 i 를 한 번 눌러 잰다. (닿은 높이 또는 None, 실패 이유 또는 None)."""
        move(x, y, z_safe)
        if sim is not None:
            if sim[i] < 0:
                move(x, y, z_start, p["down_vel"])
                return None, "가상: 측정 실패 흉내"
            top = p["base_z"] + sim[i] * p["block_h"]
            move(x, y, top, p["down_vel"])
            wait(0.3)
            return top, None
        move(x, y, z_start, p["down_vel"])
        wait(0.3)                                            # 멈춘 상태의 힘을 기준으로
        f0 = [fz() for _ in range(3)]
        f0 = [v for v in f0 if v is not None]
        if not f0:
            return None, "[E01] 툴 힘 값을 읽지 못함"
        f0 = sum(f0) / len(f0)
        task_compliance_ctrl(stx=[3000, 3000, p["probe_stiff_z"], 200, 200, 200])
        comp_on["v"] = True
        wait(0.2)
        amovel(posx([x, y, z_min, *rot]), vel=p["probe_vel"], acc=p["probe_vel"] * 4, ref=DR_BASE, mod=DR_MV_MOD_ABS)
        t0 = time.time()
        while time.time() - t0 < p["probe_timeout"]:
            f = fz()
            if f is not None and abs(f - f0) >= p["contact_force"]:
                stop_motion()
                wait(0.3)                                    # 멈춘 뒤 안정화
                top = get_current_posx(DR_BASE)[0][2]
                log.info(f"  닿음: 반력 {abs(f - f0):.2f} N (기준 {f0:.2f} N) · Z {top:.2f}")
                return top, None
            if time.time() - t0 > 0.5 and check_motion() == 0:   # 0 = 멈춤 → 끝까지 내려감
                return None, f"[E01] Z {z_min:.1f} 까지 내려가도 닿지 않음"
            wait(0.02)
        stop_motion()
        return None, f"[E01] {p['probe_timeout']:.0f}s 안에 닿지 않음"

    def measure(need):
        S.update(state="measuring", current=-1, counts=[None] * ns, heights=[None] * ns, tops_mm=[None] * ns,
                 failed=[False] * ns, reasons=[None] * ns, need=need, seq=S["seq"] + 1, msg="측정 중")
        publish()
        mode = "가상(입력한 개수로 움직임만)" if sim is not None else f"누름 측정 ({p['probe_vel']:.0f} mm/s 하강, 반력 {p['contact_force']:.1f} N 에서 멈춤)"
        log.info(f"재고 측정 시작: {mode} · 기둥 {ns}개 · 바닥판 Z {p['base_z']:.2f} · 블록 {p['block_h']:.1f} mm · "
                 f"최대 {p['max_stack']}개 · 시작 Z {z_start:.1f} · 이동 Z {z_safe:.1f}"
                 + (f" · 필요 {need}개" if need else ""))
        try:
            movej(posj(HOME_J), vel=60, acc=60)
            if p["grip_close"]:
                set_digital_output(2, 0); set_digital_output(1, 1)      # RG2: DO1 ON = 다묾
                wait(1.0)
            for i, (x, y) in enumerate(zip(xs, ys)):
                S["current"] = i; publish()
                try:
                    top, why = tap(i, x, y)
                finally:
                    compliance_off()
                    move(x, y, z_safe, p["down_vel"])
                if top is not None:
                    n, why = count_from_top(top, p)
                    S["tops_mm"][i] = round(top, 2)
                    S["heights"][i] = round(top - p["base_z"], 1)
                    S["counts"][i] = n
                S["reasons"][i] = why
                S["failed"][i] = S["counts"][i] is None
                if S["failed"][i]:
                    log.warning(f"기둥 {i + 1}: 측정 실패 — {why}")
                else:
                    log.info(f"기둥 {i + 1}: {S['counts'][i]}개 (윗면 Z {top:.2f})")
                publish()
            S["msg"] = "측정 완료"
        except Exception as e:
            S["msg"] = f"동작 오류: {e}"
            log.error(S["msg"])
        finally:
            try:
                compliance_off()
                cur = get_current_posx(DR_BASE)[0]
                if cur[2] < z_safe - 1:
                    move(cur[0], cur[1], z_safe, p["down_vel"])
            except Exception as e:
                log.error(f"마무리 중 오류: {e}")
            S["state"], S["current"] = "done", -1
            publish()
            txt = " · ".join(f"{i + 1}번 {'실패' if c is None else f'{c}개'}" for i, c in enumerate(S["counts"]))
            extra = ""
            if need > 0:
                short = need - S["total"]
                extra = f" · 필요 {need}개 → " + ("충분" if short <= 0 else f"부족 {short}개 (E02)")
            log.info(f"결과: {txt} · 합계 {S['total']}개"
                     f"{' (측정 실패 기둥 제외)' if any(S['failed']) else ''}{extra}")

    if p["once"]:
        try:
            measure(p["need"])
        except KeyboardInterrupt:
            log.warning("사용자 중단")
        time.sleep(0.5)                                      # 결과 토픽이 나가도록
        node.destroy_node(); rclpy.shutdown()
        return

    # 관제 연동: 요청을 받아 두었다가 콜백 밖에서 측정 (두산 함수가 같은 노드를 돌리므로 콜백 안에서 부르면 안 됨)
    pending = []

    def on_req(msg):
        if S["state"] == "measuring":
            log.warning("측정 중에 온 요청은 무시합니다")
            return
        try:
            req = json.loads(msg.data) if msg.data.strip() else {}
        except json.JSONDecodeError:
            req = {}
        pending.append(int(req.get("need", 0) or 0))

    node.create_subscription(String, REQ_TOPIC, on_req, 10)
    publish()
    log.info(f"재고 측정 요청 대기: {REQ_TOPIC} → 결과 {OUT_TOPIC}")
    last = 0.0
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            if pending:
                need = pending.pop(0)
                pending.clear()
                measure(need)
            if time.time() - last > 1.0:                     # 관제가 살아 있음을 알 수 있게
                publish()
                last = time.time()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            compliance_off()
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
