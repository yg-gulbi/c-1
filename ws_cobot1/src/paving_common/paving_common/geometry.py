"""작업 영역 좌표 변환과 이동 좌표 검증. ROS·로봇 없이 동작한다. 길이 단위는 mm.

작업 영역 좌표계(u, v)는 교시한 두 점으로 정한다.
- origin: 1번 칸 젠가의 바깥 모서리 (로봇 베이스 좌표 x, y)
- x_axis_point: origin에서 u축(젠가 4개가 늘어서는 방향)을 따라 간 한 점
u축에서 반시계 90°가 v축이다. Z는 로봇 베이스 Z를 그대로 쓴다.
"""
import math
from dataclasses import dataclass


@dataclass(frozen=True)
class AreaFrame:
    origin_xy: tuple
    x_axis_point_xy: tuple

    def __post_init__(self):
        dx = self.x_axis_point_xy[0] - self.origin_xy[0]
        dy = self.x_axis_point_xy[1] - self.origin_xy[1]
        if not all(map(math.isfinite, (*self.origin_xy, *self.x_axis_point_xy))):
            raise ValueError('작업 영역 교시점에 유한하지 않은 값이 있습니다')
        if math.hypot(dx, dy) < 20.0:
            raise ValueError('origin과 x_axis_point가 20 mm 이상 떨어져야 방향이 정확합니다')

    @property
    def yaw_deg(self):
        dx = self.x_axis_point_xy[0] - self.origin_xy[0]
        dy = self.x_axis_point_xy[1] - self.origin_xy[1]
        return math.degrees(math.atan2(dy, dx))

    def to_base(self, u, v):
        """작업 영역 (u, v) → 로봇 베이스 (x, y)."""
        a = math.radians(self.yaw_deg)
        return (self.origin_xy[0] + u * math.cos(a) - v * math.sin(a),
                self.origin_xy[1] + u * math.sin(a) + v * math.cos(a))


@dataclass(frozen=True)
class Workspace:
    """이동 허용 범위 (SR-S06). 베이스 좌표 기준."""
    x_range: tuple
    y_range: tuple
    z_range: tuple
    max_reach: float = 850.0  # M0609 작업 반경 900 mm에서 여유 50 mm

    def check(self, pos):
        """pos = [x, y, z, rx, ry, rz]. 문제가 없으면 None, 있으면 이유 문자열."""
        if len(pos) != 6 or not all(isinstance(p, (int, float)) and math.isfinite(p) for p in pos):
            return f'유한하지 않거나 형식이 잘못된 좌표: {pos}'
        x, y, z = pos[:3]
        for name, val, (lo, hi) in (('x', x, self.x_range), ('y', y, self.y_range), ('z', z, self.z_range)):
            if not lo <= val <= hi:
                return f'{name}={val:.1f} 가 허용 범위 {lo}~{hi} 밖입니다'
        if math.hypot(x, y) > self.max_reach:
            return f'수평 거리 {math.hypot(x, y):.1f} mm 가 {self.max_reach} mm 를 넘습니다'
        return None
