"""스크래퍼 평탄화 동작 (슥슥 삭삭) — 노션 P2 flatten 의 시제품.

시작할 때 스크래퍼를 집는다 (pick=true, 기본).
  그리퍼 벌림 → 집는 위치(pick_*) 위 pick_dz 로 이동 → down_vel 로 천천히 내려감 → 다묾 → pick_dz 만큼 들어 올림
pick=false 이고 grip_start=true 이면 홈에서 그리퍼를 벌리고 grip_wait 초 기다린 뒤 다문다 (그 사이 사람이 끼움).
끝난 뒤 스크래퍼 내려놓기는 아직 없음 (잡은 채 끝남).
높이·기울기 기준은 날 끝이다. TCP(GripperDA_v1)는 손가락 끝이므로 날 끝까지 길이 blade_len 을 툴 Z 로 보정한다.

레고 연석으로 막은 좁고 긴 통로를 긁는다. 통로는 양 끝 중심점 두 개(end0 → end1)와 안쪽 폭으로 준다.
날 폭이 통로 폭과 거의 같으면 (차이 ≤ single_lane_gap) 가운데 한 줄, 아니면 양쪽 벽에 붙인 여러 줄로 나눈다.
끝 처리 (end_mode)
  closed: 끝 연석 end_clear 앞에서 멈춘다. 모래 둔덕이 한쪽에만 쌓이지 않게 왕복(zigzag)과 같이 쓰는 것을 권장
  open  : end1 쪽이 열려 있으면 end1 을 overshoot 만큼 지나서까지 밀어 남는 모래를 밖으로 낸다
날은 바닥과 floor_angle_deg 각도가 되게 눕혀 댄다 (수직에서 90 - floor_angle_deg) (날과 나란한 수평축으로 회전, 날 끝 = TCP 는 바닥에 그대로).
  lean=drag: 손잡이가 진행 방향 앞, 날이 뒤에서 끌려옴 / push: 반대.
  양 끝에서는 항상 수직(90°). 출발하면서 ramp_len 동안 천천히 눕히고, 도착 전 ramp_len 동안 천천히 세운다.
  끝에서 한 번에 크게 눕히면 손목이 팔 길이 끝(먼 쪽)이나 몸통 쪽(가까운 쪽)으로 가서 특이점에 걸리기 때문.
  세우지 않거나(ramp_len=0) push 이면 기울인 날 윗부분이 연석 위로 나가므로
  끝에서 멈추는 거리에 (연석 높이 - 모래 높이) × tan(tilt) 를 더한다.
줄마다 이렇게 긁는다.
  1) 줄 시작점 위(안전 높이)로 이동
  2) 모래 윗면 근처까지 내려간 뒤 힘 제어로 천천히 눌러 접촉 확인 (접촉 힘 contact_force)
  3) 누르는 힘 press_force 를 유지한 채 줄 끝까지 끌기  ← "슥"
     pattern=zigzag 이면 들지 않고 다시 반대로 끌기   ← "삭"
     strokes_per_lane 번 반복
  4) 들어 올리고 다음 줄로 (blade_width - overlap 만큼 옆으로)
passes 번 전체를 반복한다.

끄는 동안은 비동기 이동(amovel)을 쓰고 툴 힘을 계속 읽는다.
  힘이 force_limit 를 넘으면 즉시 move_stop → 힘 제어 해제 → 들어 올리고 끝낸다 (E04 FORCE_OVER).
  접촉이 안 되면 (모래가 없거나 너무 낮음) 그 줄을 건너뛰고 기록한다 (E01 PROBE_TIMEOUT).
어떤 경우에도 힘·순응 제어는 finally 에서 해제한다.

좌표는 베이스 기준 [mm]. 줄을 옮기거나 끝으로 돌아갈 때는 연석 윗면(curb_top_z)보다 safe_dz 높이 든다.

실행
  ros2 run paving_scraper scraper_stroke                                  # 찍은 양 끝·자세·높이로 위치 이동 (기본)
  ros2 run paving_scraper scraper_stroke --ros-args -p force_ctrl:=true  # 힘 제어로 눌러 접촉 확인 후 끌기
  예) -p end0_x:=550.0 -p end0_y:=0.0 -p end1_x:=280.0 -p end1_y:=0.0 -p channel_width:=80.0 -p blade_width:=75.0 \
        -p surface_z:=30.0 -p curb_top_z:=50.0
"""
import math
import time

import rclpy
import DR_init

ROBOT_ID = "dsr01"
ROBOT_MODEL = "m0609"
DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL

HOME_J = [0.0, 0.0, 90.0, 0.0, 90.0, 0.0]

PARAMS = {
    # 통로 (베이스 좌표, mm) — 양 끝 연석 안쪽 면의 가운데 점
    # 실물 TP 에서 찍은 통로 양 끝 (2026-12-11, 스크래퍼를 수직으로 잡은 상태, BASE)
    #   끝 1: X 358.40 Y -124.35 Z 78.98 / A 170.91 B 179.00 C 171.66
    #   끝 2: X 663.49 Y -124.35 Z 78.99 / A 170.91 B 179.00 C 171.65
    "end0_x": 663.49, "end0_y": -124.35,   # 긁기 시작 끝 (먼 쪽)
    "end1_x": 358.40, "end1_y": -124.35,   # 긁기 방향 끝 (end_mode=open 이면 이쪽이 열린 끝)
    "channel_width": 80.0,   # 연석 안쪽 폭
    "surface_z": 80.0,       # 작업 높이 (찍은 값 78.98 에서 살짝 올림): 찍은 점의 TCP Z (blade_len=0 이면 손가락 끝이 이 높이로 일자 이동)
    "curb_top_z": 80.0,      # 연석 윗면 (모르면 작업 높이와 같게 → 이동 높이 = 작업 높이 + safe_dz)
    "taught_a": 170.91, "taught_b": 179.0, "taught_c": 171.66,   # 찍은 자세. 기울이기 전 기본 자세로 그대로 씀
    "use_taught_pose": True, # False 면 툴 Z 아래·level_axis 가 통로와 직각인 자세를 계산해서 씀
    "end_mode": "closed",    # closed / open
    "end_clear": 0.0,        # closed: end0/end1 에서 더 안쪽으로 멈추는 거리 (찍은 점이 이미 한계라 0)
    "overshoot": 30.0,       # open: end1 을 지나 더 미는 거리
    # 스크래퍼
    "blade_width": 75.0,     # 날 폭
    "blade_len": 0.0,        # 기울이는 중심과 높이 기준 = TCP 에서 툴 Z 로 이 길이만큼 아래. 0 = 손가락 끝(TCP) 기준
    # 집기: 실물 TP 에서 찍은 그리퍼 위치 (2026-12-11, BASE)
    #   X 503.23 Y -226.59 Z 92.33 / A 174.86 B 179.22 C 175.09 (J 기준 -24.40 27.52 63.22 -0.06 90.00 -24.62)
    "pick": True,            # 시작할 때 벌림 → 집는 위치로 내려가 다묾 → 들어 올림
    "pick_x": 503.23, "pick_y": -226.59, "pick_z": 92.33,
    "pick_a": 174.86, "pick_b": 179.22, "pick_c": 175.09,
    "pick_dz": 80.0,         # 집는 위치 위 이 높이에서 수직으로 내려가고, 집은 뒤 이만큼 들어 올림
    "grip_settle": 1.5,      # 그리퍼 여닫은 뒤 기다리는 시간 s
    "grip_start": False,     # pick=false 일 때만: 홈에서 벌림 → grip_wait 초 (사람이 끼움) → 다묾
    "grip_wait": 5.0,
    "floor_angle_deg": 90.0, # 끄는 동안 그리퍼와 바닥 사이 각도 (90 = 수직, 35 = 수직에서 55° 눕힘). 첫 시험은 90
    "ramp_len": 0.0,         # (수직이면 0) 양 끝에서 이 거리 동안 천천히 각도를 바꿈: 출발하며 90°→눕힘, 도착하며 눕힘→90°
    "lean": "drag",          # drag: 손잡이가 진행 방향 앞 / push: 손잡이가 뒤
    "level_axis": "y",       # 손가락 끝 라인 = 툴의 이 축 (RG2 모델: 손가락이 툴 Y 로 여닫힘). 항상 수평·통로와 직각
    "ramp_steps": 10,        # 각도 바꾸는 구간을 나누는 수 (높이를 지키려고)
    "blade_yaw": 0.0,        # 날이 긁는 방향과 직각이 되도록 툴을 더 돌리는 각도 (실물에서 맞춤)
    "single_lane_gap": 6.0,  # 통로 폭 - 날 폭 이 이하이면 가운데 한 줄
    "wall_clear": 1.5,       # 여러 줄일 때 벽과 띄우는 거리
    "overlap": 10.0,         # 여러 줄일 때 줄끼리 겹치는 폭
    # 동작
    "pattern": "zigzag",     # oneway: 끌고 들어서 돌아옴 / zigzag: 누른 채 왕복
    "strokes_per_lane": 2,   # 한 줄에서 끄는 횟수. zigzag 2 = 한 번 왕복
    "passes": 1,             # 전체 반복 (HMI 계획의 평탄화 횟수)
    "safe_dz": 50.0,         # 이동 높이 = max(surface_z, curb_top_z) + safe_dz
    "approach_dz": 15.0,     # 여기까지 일반 이동, 이 아래부터 힘으로 내려감
    "probe_depth": 15.0,     # surface_z 보다 이만큼 더 내려가도 접촉 없으면 실패
    "move_vel": 60.0,        # 일반 이동 속도 mm/s
    "stroke_vel": 3.0,       # 끄는 속도 mm/s (첫 시험은 아주 느리게)
    "down_vel": 3.0,         # 집으러 내려가기·들어 올리기·작업 높이로 내려가기 mm/s
    # 힘 (N, 툴 Z + = 아래로 누름)
    "press_force": 20.0,     # 끄는 동안 누르는 힘 (HMI 계획의 평탄화 힘)
    "contact_force": 8.0,    # 이 이상이면 접촉
    "force_limit": 30.0,     # 이 이상이면 즉시 정지 (E04)
    "probe_timeout": 10.0,   # 접촉까지 최대 시간 s
    "singular": "var_vel",   # 특이점 처리: var_vel = 경로 유지·속도만 줄임 / avoid = 두산 기본(경로를 비틀어 피함) / stop
    "force_ctrl": False,     # True: 힘 제어로 눌러 접촉 확인 후 끌기 / False: 작업 높이(surface_z)로 위치 이동만
}


def zyz_to_m(a, b, c):
    a, b, c = (math.radians(v) for v in (a, b, c))
    ca, sa, cb, sb, cc, sc = math.cos(a), math.sin(a), math.cos(b), math.sin(b), math.cos(c), math.sin(c)
    return [[ca * cb * cc - sa * sc, -ca * cb * sc - sa * cc, ca * sb],
            [sa * cb * cc + ca * sc, -sa * cb * sc + ca * cc, sa * sb],
            [-sb * cc, sb * sc, cb]]


def m_to_zyz(m):
    b = math.atan2(math.hypot(m[0][2], m[1][2]), m[2][2])
    if abs(math.sin(b)) < 1e-6:                      # 수직(특이점): a 에 몰아줌
        if m[2][2] > 0:                              # B=0: Rz(a+c)
            a = math.atan2(m[1][0], m[0][0])
        else:                                        # B=180: r00=-cos(a-c), r10=-sin(a-c)
            a = math.atan2(-m[1][0], -m[0][0])
        return [math.degrees(a), math.degrees(b), 0.0]
    a = math.atan2(m[1][2], m[0][2])
    c = math.atan2(m[2][1], -m[2][0])
    return [math.degrees(a), math.degrees(b), math.degrees(c)]


def axis_rot(k, deg):
    """베이스 좌표 축 k(단위벡터) 둘레 회전 행렬."""
    t = math.radians(deg); c, s, v = math.cos(t), math.sin(t), 1 - math.cos(t)
    x, y, z = k
    return [[c + x * x * v, x * y * v - z * s, x * z * v + y * s],
            [y * x * v + z * s, c + y * y * v, y * z * v - x * s],
            [z * x * v - y * s, z * y * v + x * s, c + z * z * v]]


def slerp_zyz(r0, r1, f):
    """두 자세(ZYZ) 사이를 f(0~1) 만큼 회전 보간."""
    a, b = zyz_to_m(*r0), zyz_to_m(*r1)
    rel = matmul([[a[j][i] for j in range(3)] for i in range(3)], b)      # a^T b
    cos_t = max(-1.0, min(1.0, (rel[0][0] + rel[1][1] + rel[2][2] - 1) / 2))
    th = math.acos(cos_t)
    if th < 1e-6:
        return list(r0)
    k = ((rel[2][1] - rel[1][2]) / (2 * math.sin(th)), (rel[0][2] - rel[2][0]) / (2 * math.sin(th)),
         (rel[1][0] - rel[0][1]) / (2 * math.sin(th)))
    return m_to_zyz(matmul(a, axis_rot(k, math.degrees(th * f))))


def matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def level_pose(n, axis, yaw_deg=0.0):
    """툴 Z = 아래, 툴 axis(x/y) = 수평축 n 인 자세(ZYZ). yaw_deg 는 실물 장착이 다를 때 Z 둘레 추가 회전."""
    t = math.radians(yaw_deg)
    k = (n[0] * math.cos(t) - n[1] * math.sin(t), n[0] * math.sin(t) + n[1] * math.cos(t), 0.0)
    z = (0.0, 0.0, -1.0)
    if axis == "y":
        ycol = k
        xcol = (ycol[1] * z[2] - ycol[2] * z[1], ycol[2] * z[0] - ycol[0] * z[2], ycol[0] * z[1] - ycol[1] * z[0])
    else:
        xcol = k
        ycol = (z[1] * xcol[2] - z[2] * xcol[1], z[2] * xcol[0] - z[0] * xcol[2], z[0] * xcol[1] - z[1] * xcol[0])
    m = [[xcol[i], ycol[i], z[i]] for i in range(3)]
    return m_to_zyz(m)


def tilted(rot0, n, d, tilt, lean):
    """기본 자세 rot0(ZYZ)를 축 n(2D 수평 또는 3D) 둘레로 tilt 만큼 기울인 자세.
    d = 진행 방향(수평 단위벡터). drag: 툴 Z(플랜지→날 끝)가 진행 반대쪽을 향함 = 손잡이가 앞."""
    if abs(tilt) < 1e-6:
        return list(rot0)
    m0 = zyz_to_m(*rot0)
    want = -1.0 if lean == "drag" else 1.0
    for sgn in (1.0, -1.0):
        k = (n[0], n[1], n[2] if len(n) > 2 else 0.0)
        m = matmul(axis_rot(k, sgn * abs(tilt)), m0)
        if (m[0][2] * d[0] + m[1][2] * d[1]) * want > 0:
            return m_to_zyz(m)
    return m_to_zyz(m)


def geometry(p):
    """통로 방향 단위벡터, 직각 벡터, 길이, 줄 오프셋(통로 중심선 기준, 직각 방향 mm) 목록."""
    dx, dy = p["end1_x"] - p["end0_x"], p["end1_y"] - p["end0_y"]
    length = math.hypot(dx, dy)
    if length < 20:
        raise ValueError("end0 와 end1 이 너무 가깝습니다")
    u = (dx / length, dy / length)
    n = (-u[1], u[0])
    gap = p["channel_width"] - p["blade_width"]
    if gap < 0:
        raise ValueError(f"날 폭 {p['blade_width']} mm 가 통로 폭 {p['channel_width']} mm 보다 큽니다")
    if gap <= p["single_lane_gap"]:
        offs = [0.0]
    else:
        half = (p["channel_width"] - p["blade_width"]) / 2 - p["wall_clear"]
        step = p["blade_width"] - p["overlap"]
        if step <= 0:
            raise ValueError("blade_width 는 overlap 보다 커야 합니다")
        k = math.ceil(2 * half / step - 1e-9)
        offs = [-half + 2 * half * i / k for i in range(k + 1)] if k > 0 else [0.0]
    return u, n, length, offs


def stroke_span(p, length):
    """중심선 위에서 날이 오가는 구간 [s0, s1] (end0 에서의 거리). 기울인 날이 연석에 안 닿게 여유를 더한다."""
    lean_clear = max(0.0, p["curb_top_z"] - p["surface_z"]) * math.tan(math.radians(abs(p["tilt_deg"])))
    if p["ramp_len"] > 0 and p["lean"] == "drag":
        lean_clear = 0.0                   # 끝에서는 서 있고, 출발할 때는 벽 반대쪽으로 기울어 있음
    s0 = p["end_clear"] + lean_clear
    s1 = length + p["overshoot"] if p["end_mode"] == "open" else length - p["end_clear"] - lean_clear
    if s1 - s0 < 20:
        raise ValueError("긁을 길이가 너무 짧습니다 (end_clear 확인)")
    if p["ramp_len"] * 2 > (s1 - s0):
        raise ValueError("ramp_len 이 너무 깁니다 (양 끝 합이 긁는 길이보다 김)")
    return s0, s1


def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node("paving_scraper", namespace=ROBOT_ID)
    DR_init.__dsr__node = node
    log = node.get_logger()
    p = {k: node.declare_parameter(k, v).value for k, v in PARAMS.items()}
    p["strokes_per_lane"] = int(p["strokes_per_lane"]); p["passes"] = int(p["passes"])
    p["tilt_deg"] = 90.0 - float(p["floor_angle_deg"])     # 내부에서는 수직에서 눕히는 각도로 계산

    try:
        import DSR_ROBOT2
        from DSR_ROBOT2 import (
            set_tool, set_tcp, set_ref_coord, movej, movel, amovel, check_motion, wait,
            get_current_posx, get_tool_force, check_force_condition,
            task_compliance_ctrl, release_compliance_ctrl, set_desired_force, release_force,
            set_digital_output, set_singular_handling, DR_AVOID, DR_VAR_VEL, DR_TASK_STOP,
            DR_BASE, DR_TOOL, DR_MV_MOD_ABS, DR_FC_MOD_REL, DR_AXIS_Z, DR_QSTOP,
        )
        from DR_common2 import posx, posj
        from dsr_msgs2.srv import MoveStop
    except ImportError as e:
        log.error(f"DSR_ROBOT2 import 실패: {e}")
        return

    if p["end_mode"] not in ("closed", "open"):
        log.error(f"end_mode 는 closed / open 중 하나: {p['end_mode']}")
        return
    if p["singular"] not in ("var_vel", "avoid", "stop"):
        log.error("singular 은 var_vel / avoid / stop"); return
    if p["level_axis"] not in ("x", "y"):
        log.error("level_axis 는 x / y"); return
    if p["lean"] not in ("drag", "push") or not 0 <= p["tilt_deg"] <= 70:
        log.error("lean 은 drag / push, floor_angle_deg 는 20~90")
        return
    if p["pattern"] not in ("oneway", "zigzag"):
        log.error(f"pattern 은 oneway / zigzag 중 하나: {p['pattern']}")
        return
    if p["press_force"] >= p["force_limit"] or p["contact_force"] >= p["force_limit"]:
        log.error("press_force, contact_force 는 force_limit 보다 작아야 합니다")
        return
    try:
        u, nv, length, offs = geometry(p)
        s0, s1 = stroke_span(p, length)
    except ValueError as e:
        log.error(str(e)); return
    if p["surface_z"] > p["curb_top_z"]:
        log.warning("surface_z 가 연석 윗면보다 높습니다. 값 확인")

    # 서비스가 발견되기 전에 부르면 요청이 사라져 영원히 기다린다 → 쓰는 서비스를 모두 먼저 기다린다
    need = ["set_singularity_handling", "set_digital_output", "set_current_tool", "set_current_tcp", "movej", "movel", "check_motion", "get_current_posx",
            "get_tool_force", "set_ref_coord", "task_compliance_ctrl", "release_compliance_ctrl",
            "set_desired_force", "release_force", "check_force_condition"]
    log.info("로봇 컨트롤러 서비스 기다리는 중 (안 뜨면 bringup·dson·도메인 확인)")
    missing = [n for n in need if not getattr(DSR_ROBOT2, "_ros2_" + n).wait_for_service(timeout_sec=10.0)]
    if missing:
        log.error(f"로봇 컨트롤러 서비스를 찾지 못했습니다: {missing} (rvir / rreal 실행 확인)")
        node.destroy_node(); rclpy.shutdown(); return
    cli_stop = node.create_client(MoveStop, "dsr_controller2/motion/move_stop")

    if set_tool("Tool Weight") != 0:
        log.warning("Tool 'Tool Weight' 설정 실패 (가상 모드에서는 정상)")
    if set_tcp("GripperDA_v1") != 0:
        log.warning("TCP 'GripperDA_v1' 설정 실패 (실물이면 스크래퍼 날 끝 TCP 확인)")

    z_safe = max(p["surface_z"], p["curb_top_z"]) + p["safe_dz"]
    z_app = p["surface_z"] + p["approach_dz"]
    z_min = p["surface_z"] - p["probe_depth"]

    def at(dist, off):
        """중심선에서 end0 부터 dist, 직각으로 off 만큼 간 점 (x, y)."""
        return (p["end0_x"] + u[0] * dist + nv[0] * off, p["end0_y"] + u[1] * dist + nv[1] * off)
    rot = {}
    state = {"way": 1}
    rec = {"strokes": 0, "skipped": [], "max_force": 0.0, "stopped": None}
    force_on = {"v": False}

    def pose(x, y, z, way=1):
        """날 끝을 (x, y, z) 에 두는 TCP 자세. way +1: end0→end1 로 갈 때 기울인 자세, -1: 반대, 0: 수직."""
        r = rot[way]
        m = zyz_to_m(*r)                   # 툴 Z(플랜지→날 끝) = 3번째 열
        L = p["blade_len"]
        return posx([x - L * m[0][2], y - L * m[1][2], z - L * m[2][2], r[0], r[1], r[2]])

    def tip_now():
        """지금 날 끝 위치 (x, y, z) = TCP + blade_len × 툴 Z."""
        c = get_current_posx(DR_BASE)[0]
        m = zyz_to_m(c[3], c[4], c[5])
        L = p["blade_len"]
        return [c[0] + L * m[0][2], c[1] + L * m[1][2], c[2] + L * m[2][2]]

    def gripper(close):
        # RG2: DO1 ON = 다묾, DO2 ON = 벌림 (rokey grip_test 와 같음)
        set_digital_output(1, 0); set_digital_output(2, 0)
        set_digital_output(1, 1 if close else 0); set_digital_output(2, 0 if close else 1)
        wait(p["grip_settle"])

    def pick_tool():
        """벌림 → 집는 위치 위 → 천천히 내려감 → 다묾 → 들어 올림."""
        r = [p["pick_a"], p["pick_b"], p["pick_c"]]
        above = posx([p["pick_x"], p["pick_y"], p["pick_z"] + p["pick_dz"], *r])
        at_pick = posx([p["pick_x"], p["pick_y"], p["pick_z"], *r])
        log.info(f"집기: 그리퍼 벌림 → 위치 ({p['pick_x']:.1f}, {p['pick_y']:.1f}) Z {p['pick_z'] + p['pick_dz']:.1f} → Z {p['pick_z']:.1f}")
        gripper(False)
        movel(above, vel=p["move_vel"], acc=p["move_vel"] * 2, ref=DR_BASE, mod=DR_MV_MOD_ABS)
        movel(at_pick, vel=p["down_vel"], acc=p["down_vel"] * 2, ref=DR_BASE, mod=DR_MV_MOD_ABS)
        gripper(True)
        log.info("집기: 그리퍼 다묾 → 들어 올림")
        movel(above, vel=p["down_vel"], acc=p["down_vel"] * 2, ref=DR_BASE, mod=DR_MV_MOD_ABS)

    def move_xy(xy, z, vel=None, way=1):
        move(xy[0], xy[1], z, vel, way)

    def move(x, y, z, vel=None, way=1):
        v = vel or p["move_vel"]
        movel(pose(x, y, z, way), vel=v, acc=v * 2, radius=0, ref=DR_BASE, mod=DR_MV_MOD_ABS)

    def fz():
        f = get_tool_force(DR_TOOL)
        return abs(f[2]) if isinstance(f, list) and len(f) >= 3 else 0.0

    def force_start():
        set_ref_coord(DR_TOOL)
        task_compliance_ctrl(stx=[3000, 3000, 500, 200, 200, 200])
        set_desired_force(fd=[0, 0, p["press_force"], 0, 0, 0], dir=[0, 0, 1, 0, 0, 0], mod=DR_FC_MOD_REL)
        force_on["v"] = True

    def force_end():
        if force_on["v"]:
            release_force()
            release_compliance_ctrl()
            set_ref_coord(DR_BASE)
            force_on["v"] = False

    def quick_stop():
        if cli_stop.wait_for_service(timeout_sec=1.0):
            fut = cli_stop.call_async(MoveStop.Request(stop_mode=DR_QSTOP))
            rclpy.spin_until_future_complete(node, fut, timeout_sec=2.0)

    def touch_down(off, dist):
        """줄 시작점에서 모래에 닿을 때까지 내려간다. 닿으면 True (힘 제어 켜진 상태)."""
        xy = at(dist, off)
        state["way"] = 0                   # 수직으로 세운 채 내려가고, 닿은 뒤 drag() 가 그 자리에서 기울임
        move_xy(xy, z_safe, way=0)
        if (not p["force_ctrl"]):
            move_xy(xy, p["surface_z"], p["down_vel"], way=0)
            return True
        move_xy(xy, z_app, p["down_vel"], way=0)
        force_start()
        t0 = time.time()
        while time.time() - t0 < p["probe_timeout"]:
            if check_force_condition(axis=DR_AXIS_Z, min=p["contact_force"], ref=DR_TOOL) == 0:
                wait(0.3)
                return True
            if tip_now()[2] <= z_min:
                log.warning(f"[E01] 줄 {off:+.0f}: Z {z_min:.1f} 까지 내려가도 접촉 없음")
                return False
            wait(0.05)
        log.warning(f"[E01] 줄 {off:+.0f}: {p['probe_timeout']:.0f}s 안에 접촉 없음")
        return False

    def run_seg(target, ori, off):
        """비동기로 한 구간 이동하며 힘 감시. 힘 초과면 정지하고 False."""
        amovel(pose(target[0], target[1], target[2], ori), vel=p["stroke_vel"], acc=p["stroke_vel"] * 2,
               radius=0, ref=DR_BASE, mod=DR_MV_MOD_ABS)
        wait(0.1)
        while check_motion() != 0:
            f = fz()
            rec["max_force"] = max(rec["max_force"], f)
            if f >= p["force_limit"]:
                quick_stop()
                rec["stopped"] = f"[E04 FORCE_OVER] 줄 {off:+.0f}: {f:.1f} N (한계 {p['force_limit']:.0f} N)"
                log.error(rec["stopped"])
                return False
            wait(0.05)
        state["way"] = ori
        return True

    def ramp(from_rot, to_rot, d_from, d_to, z, off):
        """중심선 d_from → d_to 로 가면서 자세를 from_rot → to_rot 로 잘게 나눠 천천히 바꾼다."""
        k = max(1, int(p["ramp_steps"]))
        for j in range(1, k + 1):
            f = j / k
            pt = at(d_from + (d_to - d_from) * f, off)
            rot["mix"] = slerp_zyz(from_rot, to_rot, f)
            if not run_seg((pt[0], pt[1], z), "mix", off):
                return False
        return True

    def drag(dist, off):
        """중심선 거리 dist 까지 끈다. 출발하며 천천히 눕히고, 가운데는 눕힌 채, 도착하며 천천히 세운다."""
        cur = tip_now()
        z = p["surface_z"] if (not p["force_ctrl"]) else cur[2]
        now = (cur[0] - p["end0_x"]) * u[0] + (cur[1] - p["end0_y"]) * u[1]
        way = 1 if dist > now else -1
        start_rot = list(rot[state["way"]])
        r = min(p["ramp_len"], abs(dist - now) * 0.45)
        if r <= 0:                                 # 천천히 바꾸지 않음: 제자리에서 눕히고 끌기
            if state["way"] != way:
                move(cur[0], cur[1], z, p["down_vel"], way)
            end = at(dist, off)
            ok = run_seg((end[0], end[1], z), way, off)
            if ok:
                rec["strokes"] += 1
            return ok
        a = now + way * r                          # 다 눕힌 지점
        b = dist - way * r                         # 세우기 시작 지점
        if not ramp(start_rot, rot[way], now, a, z, off):          # 출발하며 90° → 눕힘
            return False
        mid = at(b, off)
        if not run_seg((mid[0], mid[1], z), way, off):              # 눕힌 채 끌기
            return False
        if not ramp(rot[way], rot[0], b, dist, z, off):             # 도착하며 눕힘 → 90°
            return False
        state["way"] = 0
        rec["strokes"] += 1
        return True

    def lift():
        force_end()
        cur = tip_now()
        move(cur[0], cur[1], z_safe, p["down_vel"], state["way"])

    # ---------------------------------------------------------------- 실행
    log.info(f"스크래퍼 평탄화: {'힘 제어' if p['force_ctrl'] else '위치 이동(작업 높이 고정)'} · {p['pattern']} · 끝 {p['end_mode']} · "
             f"통로 {length:.0f}×{p['channel_width']:.0f} mm, 날 {p['blade_width']:.0f} mm → "
             f"줄 {len(offs)}개 (중심선에서 {', '.join(f'{o:+.1f}' for o in offs)} mm) · 구간 {s0:.0f}~{s1:.0f} mm · "
             f"줄당 {p['strokes_per_lane']}번 · {p['passes']}회 · 누르는 힘 {p['press_force']:.0f} N (한계 {p['force_limit']:.0f} N) · "
             f"이동 높이 Z {z_safe:.0f} · 바닥과 {p['floor_angle_deg']:.0f}° (수직에서 {p['tilt_deg']:.0f}°, {p['lean']}), 끝 {p['ramp_len']:.0f} mm 에서 세움")
    t_start = time.time()
    try:
        # 로봇 가까운 쪽 끝에서 손목을 기울이면 특이점 근처라, 기본(회피)이면 경로가 비틀어진다
        set_singular_handling({"var_vel": DR_VAR_VEL, "avoid": DR_AVOID, "stop": DR_TASK_STOP}[p["singular"]])
        movej(posj(HOME_J), vel=60, acc=60)
        if p["pick"]:
            pick_tool()
        elif p["grip_start"]:
            log.info(f"그리퍼 벌림 → {p['grip_wait']:.0f}초 안에 스크래퍼를 끼우세요")
            gripper(False)
            wait(p["grip_wait"])
            gripper(True)
            log.info("그리퍼 다묾 (스크래퍼 잡음)")
        cur = get_current_posx(DR_BASE)[0]
        # 툴이 아래를 보는 자세(B≈180)에서 A 를 돌리면 베이스 Z 축으로 돈다 → 날을 통로 방향에 맞춤
        if p["use_taught_pose"]:
            # 찍은 자세 그대로. 기울이는 축 = 그 자세의 손가락 끝 라인(툴 level_axis) → 라인이 제자리에서 수평 유지
            rot0 = [p["taught_a"], p["taught_b"], p["taught_c"]]
            m0 = zyz_to_m(*rot0)
            col = 1 if p["level_axis"] == "y" else 0
            axis = [m0[i][col] for i in range(3)]
            cross = abs(axis[0] * u[0] + axis[1] * u[1])
            if cross > 0.26:                # 15° 이상 어긋나면 날이 통로를 가로지르지 않음
                log.warning(f"찍은 자세의 손가락 라인이 통로와 직각에서 {math.degrees(math.asin(min(1, cross))):.0f}° 어긋남")
        else:
            rot0 = level_pose(nv, p["level_axis"], p["blade_yaw"])
            axis = (nv[0], nv[1], 0.0)
        rot[1] = tilted(rot0, axis, u, p["tilt_deg"], p["lean"])
        rot[-1] = tilted(rot0, axis, (-u[0], -u[1]), p["tilt_deg"], p["lean"])
        rot[0] = list(rot0)
        log.info(f"자세: 기본 {[round(v, 1) for v in rot0]} · 정방향 {[round(v, 1) for v in rot[1]]} · "
                 f"역방향 {[round(v, 1) for v in rot[-1]]}")
        for k in range(p["passes"]):
            for i, off in enumerate(offs):
                log.info(f"{k + 1}회 · {i + 1}/{len(offs)}번째 줄 (중심선 {off:+.1f} mm)")
                for st in range(p["strokes_per_lane"]):
                    forward = (st % 2 == 0) or p["pattern"] == "oneway"
                    if p["pattern"] == "oneway" or st == 0:
                        if not touch_down(off, s0):
                            rec["skipped"].append(round(off, 1)); lift(); break
                    ok = drag(s1 if forward else s0, off)
                    if ok:
                        log.info(f"  {'슥' if forward else '삭'} ({st + 1}/{p['strokes_per_lane']})")
                    else:
                        lift(); raise StopIteration
                    if p["pattern"] == "oneway":
                        lift()
                else:
                    if p["pattern"] == "zigzag":
                        lift()
    except StopIteration:
        pass
    except KeyboardInterrupt:
        log.warning("사용자 중단")
        quick_stop()
    except Exception as e:
        log.error(f"동작 오류: {e}")
    finally:
        try:
            force_end()
            cur = tip_now()
            if cur[2] < z_safe - 1 and rot:
                move(cur[0], cur[1], z_safe, p["down_vel"], state["way"])
        except Exception as e:
            log.error(f"마무리 중 오류: {e}")
        result = "정지 (힘 초과)" if rec["stopped"] else ("완료 (건너뛴 줄 있음)" if rec["skipped"] else "완료")
        log.info(f"결과: {result} · 끌기 {rec['strokes']}번 · 건너뛴 줄 {rec['skipped'] or '-'} · "
                 f"최대 힘 {rec['max_force']:.1f} N · {time.time() - t_start:.0f}s")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
