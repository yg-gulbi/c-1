"""단차 검사 ROS2 노드.

실행 예:
  ros2 run paving_inspect inspect_node --ros-args -p config:=/path/inspect.yaml
  ros2 run paving_inspect inspect_node --ros-args -p mode:=calibrate
  ros2 run paving_inspect inspect_node --ros-args -p cells:="[3, 7]"
  ros2 run paving_inspect inspect_node --ros-args -p decision_source:=topic   # terminal | topic | auto

결과는 /paving/inspect/result (std_msgs/String, JSON)로 칸마다 발행하고 끝나면 요약을 발행한다.
작업자 선택이 필요하면 같은 토픽에 need_decision 을 발행하고 답을 기다린다 (decision.py, README 인터페이스 절).
설치 결과는 /paving/install/result 를 구독해 FAILED/SKIPPED 칸은 재지 않는다.
나중에 공정 제어 노드와 합칠 때 Action /paving/inspect 로 바꾼다.
"""
import json
import os
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from std_msgs.msg import String

from paving_common.geometry import AreaFrame, Workspace
from paving_common.robot_io import RobotIO
from .decision import Decider, make_decider, parse_answer, parse_install_result, safe_choice
from .calibration import apply_calibration, make_record, measure_points, save_calibration, thickness_warning
from .inspector import run_inspection, summarize, write_csv


def load_config(path):
    with open(path, encoding='utf-8') as f:
        return yaml.safe_load(f)


def run_calibrate(robot, cfg, log):
    """기준 측정 (SR-F02): 기준 젠가 윗면 Z → 젠가를 빼고 바닥 Z → 두께. 실패하면 저장하지 않는다."""
    c = cfg['calibrate']
    frame = AreaFrame(tuple(cfg['area']['origin_xy']), tuple(cfg['area']['x_axis_point_xy']))
    orient = cfg['area']['tool_orient']
    pts = c['points_uv']

    # 1) 기준 젠가 윗면
    log.info('1/2 기준 젠가 윗면 측정')
    hs = cfg['judge'].get('height_source', 'contact')
    log.info(f'높이 기준: {hs} (contact = 닿는 순간 Z, settled = 멈춘 뒤 Z; 검사 판정과 같게)')
    top_z = measure_points(robot, frame, pts, c['start_z'], c['limit_z'], orient, cfg['probe'], log.info, hs)
    if top_z is None:
        log.error('윗면 측정 실패: 접촉이 없었습니다. 보정 값을 저장하지 않습니다 (SR-F02)')
        return None
    log.info(f'윗면 top_z = {top_z:.3f} mm ({hs})')

    # 2) 바닥 (기준 젠가를 뺀 뒤)
    prompt = '기준 젠가를 빼고 Enter (건너뛰려면 s): '
    log.info(prompt)
    try:
        ans = input(prompt).strip().lower()
    except EOFError:  # 터미널 입력이 없는 실행(launch 등)
        ans = 's'
    floor_z = None
    if ans == 's':
        log.warn('바닥 측정 건너뜀 → floor_z, thickness 없이 저장')
    else:
        log.info('2/2 바닥 측정')
        floor_z = measure_points(robot, frame, pts, c['start_z'], c.get('floor_limit_z', -50.0), orient,
                                 cfg['probe'], log.info, hs)
        if floor_z is None:
            log.error('바닥 측정 실패: 접촉이 없었습니다. 보정 값을 저장하지 않습니다 (SR-F02)')
            return None

    # 3) 저장
    rec = make_record(top_z, floor_z, pts, cfg['robot'].get('tcp_name', ''))
    warn = thickness_warning(rec, cfg['layout']['block'].get('thickness'))
    if warn:
        log.warn(warn)
    path = save_calibration(c.get('save_path', '~/c1_logs/inspect/calibration.yaml'), rec)
    log.info(f'보정 저장 {path}: top_z {rec["top_z"]}, floor_z {rec["floor_z"]}, 두께 {rec["thickness"]}')
    log.info('검사에 쓰려면 judge.calibration_file 에 이 경로를 넣거나 judge.target_z 를 top_z 로 바꾸세요')
    return rec


class TopicDecider(Decider):
    """need_decision 을 발행한 뒤 /paving/cmd 의 inspect_decision 답을 기다린다.
    timeout_s > 0 이고 넘으면 on_timeout. 0 이면 답이 올 때까지 기다린다."""

    def __init__(self, node, timeout_s=0.0, on_timeout='stop'):
        self.node, self.timeout_s, self.on_timeout = node, float(timeout_s), on_timeout
        self._msgs = []
        node.create_subscription(String, '/paving/cmd', lambda m: self._msgs.append(m.data), 10)

    def ask(self, alarm, cell_id, options, point=None):
        self._msgs.clear()
        log = self.node.get_logger()
        log.warn(f'작업자 선택 대기: 칸 {cell_id} {alarm} {options} (/paving/cmd inspect_decision)')
        t_end = time.monotonic() + self.timeout_s if self.timeout_s > 0 else None
        while rclpy.ok():
            rclpy.spin_once(self.node, timeout_sec=0.1)
            while self._msgs:
                choice = parse_answer(self._msgs.pop(0), cell_id, alarm)
                if choice:
                    log.info(f'작업자 선택: 칸 {cell_id} {alarm} → {choice}')
                    return choice
            if t_end is not None and time.monotonic() > t_end:
                log.warn(f'응답 시간 {self.timeout_s} s 초과 → {self.on_timeout}')
                return safe_choice(self.on_timeout, alarm)
        return 'stop'


def main(args=None):
    rclpy.init(args=args)
    tmp = rclpy.create_node('paving_inspect_param')
    default_cfg = os.path.join(get_package_share_directory('paving_inspect'), 'config', 'inspect.yaml')
    cfg_path = tmp.declare_parameter('config', default_cfg).value
    mode = tmp.declare_parameter('mode', 'inspect').value
    cells = list(tmp.declare_parameter('cells', [0]).value)
    decision_source = tmp.declare_parameter('decision_source', '').value
    tmp.destroy_node()

    cfg = load_config(cfg_path)
    node = rclpy.create_node('paving_inspect', namespace=cfg['robot']['id'])
    log = node.get_logger()
    log.info(f'설정 파일: {cfg_path}, 모드: {mode}, 칸: {cells}')
    pub = node.create_publisher(String, '/paving/inspect/result', 10)
    install_status = {}

    def on_install(m):
        r = parse_install_result(m.data)
        if r:
            install_status[r[0]] = r[1]
    node.create_subscription(String, '/paving/install/result', on_install, 10)
    ws = Workspace(**{k: (tuple(v) if isinstance(v, list) else v) for k, v in cfg['workspace'].items()})
    robot = RobotIO(node, ws, cfg['robot']['id'], cfg['robot']['model'])

    try:
        r = cfg['robot']
        robot.setup(r.get('tool_name', ''), r.get('tcp_name', ''), r.get('set_autonomous', True))
        robot.movej(r.get('home_j', [0, 0, 90, 0, 90, 0]), r.get('home_vel', 30), r.get('home_acc', 30))
        robot.gripper_close()  # 닫은 손가락 끝으로 접촉한다
        if mode == 'calibrate':
            run_calibrate(robot, cfg, log)
            return

        ok, why = apply_calibration(cfg)
        if ok or not cfg['judge'].get('calibration_file'):
            log.info(why)
        else:
            log.warn(why)  # 파일을 지정했는데 못 읽음
        log.info(f"판정: 높이 {cfg['judge'].get('height_source', 'contact')}, target_z {cfg['judge']['target_z']}, tolerance ±{cfg['judge']['tolerance']}, "
                 f"기울기 허용 {cfg['judge'].get('tilt_tol_mm', 2.0)}, 이웃 허용 {cfg['judge'].get('neighbor_tol_mm', 2.0)}, 기준 {cfg['judge'].get('reference', 'mean')}, 경계 포함 {cfg['judge'].get('boundary_inclusive', True)}")

        ids = [i for i in cells if i > 0] or None

        def publish(res):
            msg = String()
            msg.data = json.dumps({'type': 'cell', **res}, ensure_ascii=False)
            pub.publish(msg)
            extra = f", 작업자 {res['operator_action']}" if res.get('operator_action') else ''
            if res.get('missing_source') == 'install':
                extra += f", 설치 {res['install_status']}"
            if res.get('fail_reason'):
                extra = f", 사유 {res['fail_reason']}" + extra
            log.info(f"칸 {res['cell_id']}: {res['status']} 최대편차 {res['worst_dev_mm']} mm, "
                     f"기울기 {res.get('tilt_mm')} mm (기준 {res['ref_z_mm']}){extra}")
            if res.get('neighbor_detail'):
                log.info(f"  칸 {res['cell_id']} 이웃 높이차: {', '.join(res['neighbor_detail'])}")
            for d in res.get('repress_detail') or []:
                log.info(f"  칸 {res['cell_id']} 두드리기 {d}")
            if res.get('note'):
                log.info(f"  칸 {res['cell_id']} 메모: {res['note']}")

        def measured(cid, zs):
            msg = String()
            msg.data = json.dumps({'type': 'measured', 'cell_id': cid, 'z_points_mm': zs}, ensure_ascii=False)
            pub.publish(msg)
            log.info(f'칸 {cid} 측정 {zs} (판정은 전체 측정 뒤 평균 기준)')

        dcfg = cfg.get('decision', {})
        src = decision_source or dcfg.get('source', 'terminal')
        decider = make_decider(dcfg, src) if src != 'topic' else \
            TopicDecider(node, dcfg.get('timeout_s', 0), dcfg.get('on_timeout', 'stop'))

        def ask_pub(q):
            msg = String()
            msg.data = json.dumps(q, ensure_ascii=False)
            pub.publish(msg)
        decider.on_question = ask_pub
        log.info(f'작업자 선택: {src} (응답 제한 {dcfg.get("timeout_s", 0)} s, 초과 시 {dcfg.get("on_timeout", "stop")})')

        # 검사 시작 전까지 들어온 설치 결과 모으기 (1 s)
        t_end = time.monotonic() + 1.0
        while time.monotonic() < t_end and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
        log.info(f'설치 결과 {len(install_status)}칸: {dict(sorted(install_status.items()))}')

        results = run_inspection(robot, cfg, ids, on_result=publish, should_stop=lambda: not rclpy.ok(),
                                 on_measured=measured, decider=decider, install_status=dict(install_status))
        summary = summarize(results)
        path = write_csv(results, cfg['output']['csv_dir'])
        msg = String()
        msg.data = json.dumps({'type': 'summary', **summary, 'csv': path}, ensure_ascii=False)
        pub.publish(msg)
        log.info(f'검사 요약 {summary}, 기록 {path}')
    except KeyboardInterrupt:
        log.warn('Ctrl+C: 검사 중단, 결과 저장 안 됨. 진행 중이던 비동기 이동은 멈추지 않을 수 있으니 펜던트에서 정지 상태 확인')
    except Exception as e:
        log.error(f'검사 중단: {e}')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
