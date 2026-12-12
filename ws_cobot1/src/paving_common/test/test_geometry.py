import math

import pytest

from paving_common.geometry import AreaFrame, Workspace


def test_frame_identity():
    f = AreaFrame((300.0, 0.0), (400.0, 0.0))
    assert f.to_base(10, 5) == pytest.approx((310.0, 5.0))


def test_frame_rotated_90():
    f = AreaFrame((300.0, 100.0), (300.0, 200.0))
    assert f.yaw_deg == pytest.approx(90.0)
    assert f.to_base(10, 5) == pytest.approx((295.0, 110.0))


def test_frame_rejects_close_points():
    with pytest.raises(ValueError):
        AreaFrame((0, 0), (5, 5))


WS = Workspace((-800, 800), (-800, 800), (0, 600))


@pytest.mark.parametrize('pos', [
    [math.nan, 0, 100, 0, 180, 0],
    [math.inf, 0, 100, 0, 180, 0],
    [0, 0, -5, 0, 180, 0],
    [700, 700, 100, 0, 180, 0],
    [1, 2, 3],
])
def test_workspace_rejects(pos):
    assert WS.check(pos) is not None


def test_workspace_accepts():
    assert WS.check([400, 100, 150, 0, 180, 0]) is None
