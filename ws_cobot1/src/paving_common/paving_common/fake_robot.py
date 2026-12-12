"""로봇 없이 검사 흐름을 시험하는 가짜 RobotIO. surface(x, y) 가 그 위치의 접촉 Z(없으면 None)를 돌려준다."""
from .robot_io import ProbeResult, TapResult, end_of_travel, retry_early_stop


class FakeRobotIO:
    def __init__(self, workspace, surface, fail_movel=False, on_tap=None, tap_force=10.0):
        """on_tap(x, y, taps): 두드릴 때 불림 (시험에서 표면 높이를 바꾸는 용도). tap_force: 치는 힘 흉내(N)."""
        self.ws, self.surface, self.fail_movel = workspace, surface, fail_movel
        self.on_tap, self.tap_force = on_tap, tap_force
        self.log = []

    def tap_down(self, x, y, z_top, orient, t, z_min=None):
        self.log.append(('tap', round(x, 3), round(y, 3)))
        if self.tap_force > t.get('abort_force_n', 80.0):
            return TapResult(False, 1, self.tap_force, 'abort_force')
        n = int(t.get('count', 5))
        over = n if self.tap_force > t.get('max_force_n', 30.0) else 0
        if self.on_tap:
            self.on_tap(x, y, n)
        return TapResult(True, n, self.tap_force, over_force=over)

    def movej(self, joints, vel, acc):
        self.log.append(('movej', tuple(joints)))

    def setup(self, tool_name='', tcp_name='', autonomous=True):
        self.log.append(('setup', tool_name, tcp_name))

    def movel(self, pos, vel, acc):
        why = self.ws.check(pos)
        if why:
            raise ValueError(f'이동 거부 (SR-S06): {why}')
        if self.fail_movel:
            raise RuntimeError('movel 실패 (가짜 로봇)')
        self.log.append(('movel', tuple(round(v, 3) for v in pos)))

    def gripper_close(self, wait_s=0):
        self.log.append(('gripper', 'close'))

    def gripper_open(self, wait_s=0):
        self.log.append(('gripper', 'open'))

    def probe_z(self, x, y, z_start, z_limit, orient, p):
        """surface 가 ('stop', z) 를 돌려주면 그 높이에서 힘 없이 하강이 끝난 것으로 흉내 (rest_contact/early_stop)."""
        return retry_early_stop(lambda: self._probe_once(x, y, z_start, z_limit, orient, p), self.log)

    def _probe_once(self, x, y, z_start, z_limit, orient, p):
        if self.ws.check([x, y, z_start, *orient]) or self.ws.check([x, y, z_limit, *orient]):
            return ProbeResult(False, reason='invalid_target')
        self.log.append(('probe', round(x, 3), round(y, 3)))
        z = self.surface(x, y)
        if isinstance(z, tuple):
            return end_of_travel(z[1], z_limit, 1.0, p.get('rest_margin_mm', 2.0), p.get('rest_below_z'))
        if z is None:
            return ProbeResult(False, reason='timeout')
        if z < z_limit:
            return ProbeResult(False, reason='below_limit')
        return ProbeResult(True, z, 'contact', p['contact_n'], z)
