"""DSR_ROBOT2 호출을 한 곳에 모은 래퍼. 모든 파트가 이 클래스로 로봇을 움직인다.

- 이동 전에 Workspace.check()로 좌표를 검증한다 (SR-S06).
- probe_z(): 힘 제어로 천천히 내려가 접촉 높이를 잰다 (SR-F02, F03, F11 공용).
  접촉 판정은 get_tool_force(DR_BASE)의 Fz가 내려가기 전 값보다 contact_n 이상 변했을 때다.
  제한 시간과 최저 높이를 둬서 접촉이 없으면 멈춘다 (SR-S07).
"""
import time
from dataclasses import dataclass


@dataclass
class ProbeResult:
    ok: bool
    z: float = None          # 접촉 시 TCP Z (mm, 베이스 기준)
    reason: str = ''         # 'contact' | 'rest_contact' | 'timeout' | 'below_limit' | 'invalid_target' | 'error'
    peak_force: float = 0.0
    z_contact: float = None  # 힘이 contact_n을 넘은 순간 읽은 TCP Z (멈추기 전). z는 멈추고 settle_s 뒤 Z


def retry_early_stop(probe_once, log=None):
    """probe_once() 가 early_stop 이면 한 번 더 부른다. 두 번째 결과를 그대로 돌려준다."""
    r = probe_once()
    if r.reason == 'early_stop':
        if log is not None:
            msg = f'하강이 z={r.z:.2f} 에서 힘 없이 끝남 (early_stop) → 같은 점 다시 측정'
            (log.warn(msg) if hasattr(log, 'warn') else log.append(('early_stop', r.z)))
        r = probe_once()
        if r.reason == 'early_stop':
            r.reason = 'early_stop>early_stop'
    return r


@dataclass
class TapResult:
    ok: bool                 # False면 힘 한계 초과·좌표 거부·오류로 중단
    taps: int = 0            # 실제로 친 횟수
    peak_force: float = 0.0  # 치는 동안 Fz 변화 최댓값 (N)
    reason: str = 'done'     # 'done' | 'abort_force' | 'invalid_target' | 'error: ...'
    over_force: int = 0      # max_force_n 을 넘어 그 타격만 일찍 들어 올린 횟수


def tap_targets(z_top, t, z_min=None):
    """톡톡 치기 높이 (ROS 없음). 시작(복귀) Z = 윗면 + lift_mm, 치는 Z = 윗면 - depth_mm (z_min 아래로는 안 감)."""
    z_up = z_top + t.get('lift_mm', 5.0)
    z_down = z_top - t.get('depth_mm', 2.0)
    if z_min is not None:
        z_down = max(z_down, z_min)
    return z_up, z_down


def end_of_travel(actual_z, z_limit, peak_force, rest_margin=2.0, rest_below_z=None):
    """최저 높이까지 명령 이동이 끝났는데 힘이 contact_n에 못 미친 경우의 판정 (ROS 없음).
    순응제어(Z 강성이 낮음)라 바닥에 닿아도 힘이 약하면(예: 200 N/m × 9 mm ≈ 1.8 N) 감지되지 않고 끝난다.
    실제 Z가 z_limit + rest_margin 보다 위에 멈춰 있으면 그 높이에 무언가 있다고 보고 'rest_contact',
    아니면 정말 아무것도 없이 최저 높이까지 내려간 것이라 'below_limit'.
    rest_below_z(= target_z - missing_below) 가 주어지면 그보다 낮은 곳(빈칸 바닥 영역)에서 끝났을 때만
    rest_contact 로 인정한다. 그보다 위에서 힘 없이 끝났으면 'early_stop'(측정 실패, ok=False).
    (12-12 실기: 두드린 뒤 재측정이 8.4 → 4.46 에서 끝나 윗면으로 잘못 기록되고, 그 값으로 허공을 두드림)"""
    if actual_z is not None and rest_below_z is not None and actual_z > rest_below_z:
        return ProbeResult(False, actual_z, 'early_stop', peak_force)
    if actual_z is not None and actual_z > z_limit + rest_margin:
        return ProbeResult(True, actual_z, 'rest_contact', peak_force)
    return ProbeResult(False, None, 'below_limit', peak_force)


class RobotIO:
    def __init__(self, node, workspace, robot_id='dsr01', robot_model='m0609'):
        import DR_init
        # 클래스 안에서 DR_init.__dsr__id 로 쓰면 이름 맹글링(_RobotIO__dsr__id)이 일어나므로 setattr 사용
        setattr(DR_init, '__dsr__id', robot_id)
        setattr(DR_init, '__dsr__model', robot_model)
        setattr(DR_init, '__dsr__node', node)
        import DSR_ROBOT2 as dr  # DR_init 설정 뒤에 불러와야 한다
        from DR_common2 import posj, posx
        self.dr, self.posx, self.posj, self.node, self.ws = dr, posx, posj, node, workspace
        self.log = node.get_logger()
        self.log.info(f'DSR_ROBOT2 연결: id={robot_id}, model={robot_model}')

    # 기본 설정
    def setup(self, tool_name='', tcp_name='', autonomous=True):
        """이름이 빈 값이면 건너뛴다 (에뮬레이터에는 티치펜던트 등록 이름이 없을 수 있음)."""
        if autonomous:
            self.log.info('로봇 모드 → AUTONOMOUS')
            self.dr.set_robot_mode(self.dr.ROBOT_MODE_AUTONOMOUS)
        if tool_name:
            self.log.info(f'set_tool({tool_name})')
            self.dr.set_tool(tool_name)
        else:
            self.log.info('tool_name 비어 있음 → set_tool 건너뜀')
        if tcp_name:
            self.log.info(f'set_tcp({tcp_name})')
            self.dr.set_tcp(tcp_name)
        else:
            self.log.info('tcp_name 비어 있음 → set_tcp 건너뜀 (플랜지 기준 좌표로 움직임)')
        pos = self.current_pos()
        self.log.info('현재 위치 x=%.1f y=%.1f z=%.1f rx=%.1f ry=%.1f rz=%.1f' % tuple(pos))

    # 이동
    def movel(self, pos, vel, acc):
        why = self.ws.check(pos)
        if why:
            raise ValueError(f'이동 거부 (SR-S06): {why}')
        self.log.info('movel → x=%.1f y=%.1f z=%.1f rx=%.1f ry=%.1f rz=%.1f' % tuple(pos))
        ret = self.dr.movel(self.posx(*pos), vel=vel, acc=acc)
        if ret != 0:
            raise RuntimeError(f'movel 실패 (ret={ret}). 컨트롤러 알람을 확인하세요')
        now = self.current_pos()
        err = max(abs(now[i] - pos[i]) for i in range(3))
        if err > self.POS_TOL_MM:
            raise RuntimeError('movel 뒤 위치가 목표와 %.1f mm 다릅니다 (현재 x=%.1f y=%.1f z=%.1f). '
                               '이동이 거부된 것으로 보고 멈춥니다' % (err, *now[:3]))

    POS_TOL_MM = 2.0

    def movej(self, joints, vel, acc):
        """관절 이동. 시작할 때 준비 자세로 가서 특이 자세(관절 전부 0)를 피한다."""
        if len(joints) != 6:
            raise ValueError(f'관절 값은 6개여야 합니다: {joints}')
        self.log.info('movej → ' + ', '.join('%.1f' % j for j in joints))
        ret = self.dr.movej(self.posj(*joints), vel=vel, acc=acc)
        if ret != 0:
            raise RuntimeError(f'movej 실패 (ret={ret}). 컨트롤러 알람을 확인하세요')
        pos = self.current_pos()
        self.log.info('준비 자세 도착 x=%.1f y=%.1f z=%.1f rx=%.1f ry=%.1f rz=%.1f' % tuple(pos))

    def current_pos(self):
        pos, _ = self.dr.get_current_posx(ref=self.dr.DR_BASE)
        return list(pos)

    # 그리퍼 (RG2): jhk 브랜치 설치 코드(rokey/block_place_rows.py)와 같게 DO1 오므리기, DO3 벌리기
    DO_CLOSE = 1
    DO_OPEN = 3

    def gripper_close(self, wait_s=1.0):
        self.log.info(f'그리퍼 닫기 (DO{self.DO_CLOSE}=1, DO{self.DO_OPEN}=0)')
        self.dr.set_digital_output(self.DO_OPEN, 0)
        self.dr.set_digital_output(self.DO_CLOSE, 1)
        time.sleep(wait_s)

    def gripper_open(self, wait_s=1.0):
        self.log.info(f'그리퍼 열기 (DO{self.DO_CLOSE}=0, DO{self.DO_OPEN}=1)')
        self.dr.set_digital_output(self.DO_CLOSE, 0)
        self.dr.set_digital_output(self.DO_OPEN, 1)
        time.sleep(wait_s)

    # 접촉 측정
    def probe_z(self, x, y, z_start, z_limit, orient, p):
        """(x, y) 위 z_start에서 내려가 접촉 Z를 잰다. z_limit 아래로는 내려가지 않는다.
        p: dict(probe_vel, contact_n, timeout_s, settle_s, approach_vel, approach_acc, stiffness,
                rest_below_z(선택: 이보다 위에서 힘 없이 끝나면 early_stop))
        early_stop 이면 같은 점을 한 번 더 잰다. 또 early_stop 이면 ok=False 로 돌려준다."""
        return retry_early_stop(lambda: self._probe_once(x, y, z_start, z_limit, orient, p), self.log)

    def _probe_once(self, x, y, z_start, z_limit, orient, p):
        start = [x, y, z_start, *orient]
        if self.ws.check(start) or self.ws.check([x, y, z_limit, *orient]):
            self.log.warn(f'측정 거부 (SR-S06): ({x:.1f}, {y:.1f}) z {z_start:.1f}→{z_limit:.1f}')
            return ProbeResult(False, reason='invalid_target')
        dr = self.dr
        vel = p.get('probe_vel', 10.0)
        timeout = max(p['timeout_s'], (z_start - z_limit) / vel + 5.0)
        self.log.info(f'접촉 측정 시작 ({x:.1f}, {y:.1f}) z {z_start:.1f}→최저 {z_limit:.1f}, {vel} mm/s')
        self.movel(start, p['approach_vel'], p['approach_acc'])
        # jhk 설치 코드(push_until_wall)와 같은 방식: 순응제어 켜고 amovel로 천천히 내려가다 힘 변화로 정지.
        # (v0.6까지는 set_desired_force 5 N으로 내려갔는데 빈 공간에서 거의 안 내려가 timeout 남)
        dr.set_ref_coord(dr.DR_BASE)
        dr.task_compliance_ctrl(p['stiffness'])
        result = ProbeResult(False, reason='timeout')
        try:
            time.sleep(p['settle_s'])
            f0 = dr.get_tool_force(dr.DR_BASE)[2]
            dr.amovel(self.posx(x, y, z_limit, *orient), vel=vel, acc=vel,
                      ref=dr.DR_BASE, mod=dr.DR_MV_MOD_ABS)
            t_end = time.monotonic() + timeout
            while time.monotonic() < t_end:
                df = abs(dr.get_tool_force(dr.DR_BASE)[2] - f0)
                result.peak_force = max(result.peak_force, df)
                if df >= p['contact_n']:
                    t_q = time.monotonic()
                    z_hit = self.current_pos()[2]  # 감지 순간 높이 (눌림량 확인용 기록, 판정에는 안 씀)
                    q_ms = (time.monotonic() - t_q) * 1000.0
                    self._move_stop()
                    time.sleep(p['settle_s'])  # 멈춘 뒤 높이를 읽는다 (판정에 쓰는 값)
                    result = ProbeResult(True, self.current_pos()[2], 'contact', result.peak_force, z_hit)
                    self.log.info(f'감지 순간 z_contact={z_hit:.3f}, 멈춘 뒤 z={result.z:.3f}, '
                                  f'sink={z_hit - result.z:+.3f} mm (z_contact 조회 {q_ms:.0f} ms)')
                    break
                if dr.check_motion() == 0:  # 최저 높이까지 명령 이동 끝, 힘은 contact_n 미만
                    time.sleep(p['settle_s'])
                    result = end_of_travel(self.current_pos()[2], z_limit, result.peak_force,
                                           p.get('rest_margin_mm', 2.0), p.get('rest_below_z'))
                    break
                time.sleep(0.01)
            else:
                self._move_stop()
        except Exception as e:  # 로봇 연결 끊김 등은 상위에서 정지 처리
            try:
                self._move_stop()
            except Exception:
                pass
            result = ProbeResult(False, reason=f'error: {e}')
        finally:
            time.sleep(0.3)
            dr.release_compliance_ctrl()
        self.log.info(f'접촉 측정 결과: {result}')
        self.movel(start, p['approach_vel'], p['approach_acc'])  # 측정 후 다시 위로
        return result

    # 두드려 넣기 (repress, SR-F12)
    def tap_down(self, x, y, z_top, orient, t, z_min=None):
        """(x, y)의 윗면 z_top 을 짧게 여러 번 친다. 순응제어 상태에서 z_up ↔ z_down 왕복을 t['count']회.
        매 타격 중 Fz 변화가 t['max_force_n']를 넘으면 그 타격만 멈추고 위로 복귀한 뒤 다음 타격을 계속한다(over_force 횟수).
        t['abort_force_n']를 넘으면 즉시 멈추고 위로 복귀, 남은 타격 없이 ok=False(abort_force).
        t: dict(count, lift_mm, depth_mm, vel, acc, stiffness, max_force_n, settle_s)"""
        z_up, z_down = tap_targets(z_top, t, z_min)
        up = [x, y, z_up, *orient]
        down = [x, y, z_down, *orient]
        if self.ws.check(up) or self.ws.check(down):
            self.log.warn(f'두드리기 거부 (SR-S06): ({x:.1f}, {y:.1f}) z {z_up:.1f}↔{z_down:.1f}')
            return TapResult(False, reason='invalid_target')
        dr = self.dr
        vel, acc = t.get('vel', 40.0), t.get('acc', t.get('vel', 40.0))
        limit = t.get('max_force_n', 30.0)
        abort = t.get('abort_force_n', 80.0)
        self.log.info(f'두드리기 시작 ({x:.1f}, {y:.1f}) z {z_up:.2f}↔{z_down:.2f}, {t.get("count", 5)}회, '
                      f'{vel} mm/s, 힘 한계 {limit} N(그 타격만 중단) / {abort} N(전체 중단)')
        self.movel(up, t.get('approach_vel', 30), t.get('approach_acc', 30))
        dr.set_ref_coord(dr.DR_BASE)
        dr.task_compliance_ctrl(t.get('stiffness', [3000, 3000, 1500, 200, 200, 200]))
        res = TapResult(True)
        try:
            time.sleep(t.get('settle_s', 0.3))
            f0 = dr.get_tool_force(dr.DR_BASE)[2]
            for _ in range(int(t.get('count', 5))):
                dr.amovel(self.posx(*down), vel=vel, acc=acc, ref=dr.DR_BASE, mod=dr.DR_MV_MOD_ABS)
                t_end = time.monotonic() + abs(z_up - z_down) / vel + 3.0
                while time.monotonic() < t_end and dr.check_motion() != 0:
                    df = abs(dr.get_tool_force(dr.DR_BASE)[2] - f0)
                    res.peak_force = max(res.peak_force, df)
                    if df > abort:
                        self._move_stop()
                        res.ok, res.reason = False, 'abort_force'
                        break
                    if df > limit:
                        self._move_stop()
                        res.over_force += 1
                        break
                    time.sleep(0.005)
                res.taps += 1
                # 바로 시작 높이로 복귀 (순응제어 중이라 위치 확인 없이 movel)
                dr.movel(self.posx(*up), vel=vel, acc=acc, ref=dr.DR_BASE, mod=dr.DR_MV_MOD_ABS)
                if not res.ok:
                    break
        except Exception as e:
            try:
                self._move_stop()
            except Exception:
                pass
            res = TapResult(False, res.taps, res.peak_force, f'error: {e}')
        finally:
            time.sleep(0.3)
            dr.release_compliance_ctrl()
        self.log.info(f'두드리기 결과: {res}')
        self.movel(up, t.get('approach_vel', 30), t.get('approach_acc', 30))
        return res

    def _move_stop(self):
        """amovel 정지 (jhk 설치 코드와 같게 motion/move_stop 서비스, DR_QSTOP)."""
        from dsr_msgs2.srv import MoveStop
        import rclpy
        if not hasattr(self, '_stop_cli'):
            self._stop_cli = self.node.create_client(MoveStop, 'motion/move_stop')
        req = MoveStop.Request()
        req.stop_mode = self.dr.DR_QSTOP
        fut = self._stop_cli.call_async(req)
        rclpy.spin_until_future_complete(self.node, fut, timeout_sec=2.0)
