import pytest

from paving_inspect.layout import build_cells, inspect_order

LAYOUT = {'cols': 4, 'rows': 3, 'block': {'length': 75.0, 'width': 25.0, 'thickness': 15.0},
          'joint_gap': 2.0, 'pattern': 'grid', 'probe_offsets_u': [-25.0, 25.0], 'numbering': 'legacy'}


def test_grid_4x3():
    cells = build_cells(LAYOUT)
    assert len(cells) == 12
    assert sum(len(c.points_uv) for c in cells) == 24
    assert cells[0].center_uv == pytest.approx((37.5, 12.5))
    assert cells[3].center_uv == pytest.approx((3 * 77 + 37.5, 12.5))
    assert cells[11].center_uv == pytest.approx((3 * 77 + 37.5, 2 * 27 + 12.5))


def test_staggered_offsets_odd_rows():
    cells = build_cells({**LAYOUT, 'pattern': 'staggered'})
    assert cells[4].center_uv[0] - cells[0].center_uv[0] == pytest.approx(38.5)
    assert cells[8].center_uv[0] == pytest.approx(cells[0].center_uv[0])


def test_serpentine_order():
    order = [c.cell_id for c in inspect_order(build_cells(LAYOUT), 4)]
    assert order == [1, 2, 3, 4, 8, 7, 6, 5, 9, 10, 11, 12]


def test_probe_point_too_close_to_edge():
    with pytest.raises(ValueError):
        build_cells({**LAYOUT, 'probe_offsets_u': [35.0]})


def test_centered_in_sidewalk_from_map():
    lay = {**LAYOUT, 'block': {'length': 75.0, 'width': 24.0, 'thickness': 14.0},
           'joint_gap_u': 1.0, 'joint_gap_v': 2.0}
    cells = build_cells(lay, (304.792, 80.208))
    us = [u for c in cells for u, _ in [c.center_uv]]
    assert min(us) - 37.5 == pytest.approx((304.792 - 303.0) / 2)
    assert cells[0].center_uv[1] - 12.0 == pytest.approx((80.208 - 76.0) / 2)


def test_overflow_rejected():
    # 25 mm 폭 젠가, 줄눈 2 mm 로 4개를 길이 방향에 놓으면 306 mm > 304.8 mm
    with pytest.raises(ValueError):
        build_cells(LAYOUT, (304.792, 80.208))


def test_ui_numbering_matches_hmi_install_order():
    # HMI protocol.install_order(rows=3, cols=4): 인덱스 r*cols+c 순서 [0,1,2,3, 7,6,5,4, 8,9,10,11], 번호 = 순서 위치+1
    hmi_order = [0, 1, 2, 3, 7, 6, 5, 4, 8, 9, 10, 11]
    cells = build_cells({**LAYOUT, 'numbering': 'ui'})
    for c in cells:
        assert hmi_order.index(c.row * 4 + c.col) + 1 == c.cell_id
    by_pos = {(c.pr, c.pc): c.cell_id for c in cells}
    # 위치 표 (pr 0 = v 최소 = 도로 쪽, pc 0 = 로봇 쪽)
    assert [by_pos[(2, pc)] for pc in range(4)] == [1, 2, 3, 4]       # 먼 줄 (v 최대)
    assert [by_pos[(1, pc)] for pc in range(4)] == [8, 7, 6, 5]
    assert [by_pos[(0, pc)] for pc in range(4)] == [9, 10, 11, 12]
    assert next(c for c in cells if c.cell_id == 1).row == 0          # r=0 = 먼 줄


def test_ui_numbering_keeps_short_travel_order():
    order = [c.cell_id for c in inspect_order(build_cells({**LAYOUT, 'numbering': 'ui'}), 4)]
    assert order == [9, 10, 11, 12, 5, 6, 7, 8, 1, 2, 3, 4]


def test_numbering_invalid():
    with pytest.raises(ValueError):
        build_cells({**LAYOUT, 'numbering': 'abc'})
