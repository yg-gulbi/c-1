"""기준 측정(calibrate, SR-F02) 결과 계산·저장·불러오기. ROS에 의존하지 않는다.

calibrate 모드 흐름 (inspect_node.py):
  1) 기준 젠가 윗면 Z를 calibrate.points_uv 에서 재서 평균 → top_z
  2) 기준 젠가를 빼고 같은 XY에서 바닥 Z를 잰다 → floor_z, thickness = top_z - floor_z
  3) calibrate.save_path 에 저장. 측정 실패면 저장하지 않는다.
검사 모드에서 judge.calibration_file 이 있으면 그 파일의 top_z 로 judge.target_z 를 덮어쓴다.
"""
import os
from datetime import datetime

import yaml

THICKNESS_WARN_MM = 1.0


def measure_points(robot, frame, points_uv, z_start, z_limit, orient, probe_cfg, log=None, height_source='settled'):
    """points_uv 마다 접촉 측정. 모두 성공하면 평균 Z, 하나라도 실패하면 None (SR-F02).
    height_source='contact' 면 닿는 순간 Z(없으면 멈춘 뒤 Z)를 쓴다 — 검사 판정(judge.height_source)과 맞춘다."""
    zs = []
    for u, v in points_uv:
        x, y = frame.to_base(u, v)
        r = robot.probe_z(x, y, z_start, z_limit, list(orient), probe_cfg)
        if log:
            log(f'측정점 (u={u}, v={v}) → {r}')
        if not r.ok:
            return None
        zc = getattr(r, 'z_contact', None)
        zs.append(zc if height_source == 'contact' and zc is not None else r.z)
    return sum(zs) / len(zs) if zs else None


def make_record(top_z, floor_z, points_uv, tcp_name, now=None):
    """저장할 보정 기록. floor_z가 None(바닥 측정 건너뜀)이면 thickness도 None."""
    return {
        'time': (now or datetime.now()).isoformat(timespec='seconds'),
        'top_z': round(float(top_z), 3),
        'floor_z': None if floor_z is None else round(float(floor_z), 3),
        'thickness': None if floor_z is None else round(float(top_z) - float(floor_z), 3),
        'points_uv': [list(map(float, p)) for p in points_uv],
        'tcp_name': tcp_name,
    }


def thickness_warning(record, nominal, limit=THICKNESS_WARN_MM):
    """잰 두께가 layout.block.thickness 와 limit 넘게 다르면 경고 문구, 아니면 None."""
    t = record.get('thickness')
    if t is None or nominal is None:
        return None
    if abs(t - nominal) > limit:
        return f'잰 두께 {t:.2f} mm 가 설정 두께 {nominal} mm 와 {abs(t - nominal):.2f} mm 다릅니다 (허용 {limit} mm)'
    return None


def save_calibration(path, record):
    """record 를 yaml 로 저장하고 실제 경로를 돌려준다."""
    p = os.path.expanduser(path)
    os.makedirs(os.path.dirname(p) or '.', exist_ok=True)
    with open(p, 'w', encoding='utf-8') as f:
        yaml.safe_dump(record, f, allow_unicode=True, sort_keys=False)
    return p


def load_calibration(path):
    """보정 파일을 읽는다. 경로가 비었거나, 파일이 없거나, 형식이 틀리거나, top_z 가 숫자가 아니면 None."""
    if not path:
        return None
    p = os.path.expanduser(path)
    try:
        with open(p, encoding='utf-8') as f:
            data = yaml.safe_load(f)
    except (OSError, yaml.YAMLError):
        return None
    if not isinstance(data, dict) or not isinstance(data.get('top_z'), (int, float)) \
            or isinstance(data.get('top_z'), bool):
        return None
    return data


def apply_calibration(cfg):
    """judge.calibration_file 이 있으면 그 top_z 로 cfg['judge']['target_z'] 를 바꾼다.
    돌려주는 값: (적용 여부, 메시지). 파일을 지정했는데 못 읽으면 바꾸지 않고 (False, 이유)."""
    path = cfg.get('judge', {}).get('calibration_file', '')
    if not path:
        return False, 'judge.calibration_file 비어 있음 → 설정의 target_z 사용'
    data = load_calibration(path)
    if data is None:
        return False, f'보정 파일 {path} 을 읽지 못했습니다 → 설정의 target_z {cfg["judge"]["target_z"]} 사용'
    old = cfg['judge']['target_z']
    cfg['judge']['target_z'] = float(data['top_z'])
    return True, f'보정 파일 {path} ({data.get("time")}) → target_z {old} 를 {data["top_z"]} 로 바꿈'
