"""로봇 없이 검사 흐름을 시험하는 가짜 RobotIO. surface(x, y) 가 그 위치의 접촉 Z(없으면 None)를 돌려준다."""
from .robot_io import ProbeResult, TapResult


class FakeRobotIO:
    def __init__(self, workspace, surface, fail_movel=False, on_tap=None, tap_force=10.0):
        """on_tap(x, y, taps): 두드릴 때 불림 (시험에서 표면 높이를 바꾸는 용도). tap_force: 치는 힘 흉내(N)."""
        self.ws, self.surface, self.fail_movel = workspace, surface, fail_movel
        self.on_tap, self.tap_force = on_tap, tap_force
        self.log = []

    def tap_down(self, x, y, z_top, orient, t, z_min=None):
        self.log.append(('tap', round(x, 3), round(y, 3)))
        if self.tap_force > t.get('max_force_n', 30.0):
            return TapResult(False, 1, self.tap_force, 'over_force')
        n = int(t.get('count', 5))
        if self.on_tap:
            self.on_tap(x, y, n)
        return TapResult(True, n, self.tap_force)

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
        if self.ws.check([x, y, z_start, *orient]) or self.ws.check([x, y, z_limit, *orient]):
            return ProbeResult(False, reason='invalid_target')
        self.log.append(('probe', round(x, 3), round(y, 3)))
        z = self.surface(x, y)
        if z is None:
            return ProbeResult(False, reason='timeout')
        if z < z_limit:
            return ProbeResult(False, reason='below_limit')
        return ProbeResult(True, z, 'contact', p['contact_n'], z)
