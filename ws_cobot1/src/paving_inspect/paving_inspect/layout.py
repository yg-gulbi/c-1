"""젠가 배치 → 칸 목록과 측정점 (작업 영역 u, v 좌표). 로봇 없이 동작."""
from dataclasses import dataclass, field


@dataclass
class Cell:
    cell_id: int          # 칸 번호 (1부터). numbering: ui 면 HMI 설치 순서 번호, legacy 면 예전 번호
    row: int              # 번호 기준 줄 (ui: 0 = 로봇에서 가장 먼 줄 = v가 가장 큰 줄)
    col: int              # 번호 기준 칸 (0 = 로봇 쪽, u가 작은 쪽)
    center_uv: tuple
    points_uv: list = field(default_factory=list)
    pr: int = 0           # 위치 기준 줄 (v 순서, 0 = v가 가장 작은 줄). 측정 순서에 쓴다
    pc: int = 0           # 위치 기준 칸 (u 순서)


def cell_number(pr, pc, rows, cols, numbering='ui'):
    """위치(pr: v 순서, pc: u 순서) → (칸 번호, 번호 기준 줄, 번호 기준 칸).
    ui: HMI(paving_hmi/protocol.py install_order)와 같은 규칙. 로봇에서 가장 먼 줄(v 최대)이 r=0,
        r 짝수 줄은 로봇 쪽(u 작은 쪽)부터, 홀수 줄은 반대로 지그재그. 칸 번호 = 설치 순서 번호.
        HMI 인덱스 = r*cols + c, 번호 = install_order 안의 위치 + 1.
    legacy: 예전 번호 (v 최소 줄부터, 줄 안에서 u 증가)."""
    if numbering == 'legacy':
        return pr * cols + pc + 1, pr, pc
    if numbering != 'ui':
        raise ValueError(f'layout.numbering 은 ui | legacy 중 하나여야 합니다: {numbering}')
    r, c = rows - 1 - pr, pc
    k = c if r % 2 == 0 else cols - 1 - c
    return r * cols + k + 1, r, c


def grid_extent(layout):
    """배치 전체의 (u 길이, v 폭). staggered면 반 칸만큼 길어진다."""
    L, W = layout['block']['length'], layout['block']['width']
    gu, gv = gaps(layout)
    rows, cols = int(layout['rows']), int(layout['cols'])
    eu = cols * L + (cols - 1) * gu
    if layout.get('pattern', 'grid') == 'staggered' and rows > 1:
        eu += (L + gu) / 2
    return eu, rows * W + (rows - 1) * gv


def gaps(layout):
    g = layout.get('joint_gap', 0.0)
    return layout.get('joint_gap_u', g), layout.get('joint_gap_v', g)


def build_cells(layout, area_size_uv=None):
    """area_size_uv=(길이, 폭)을 주면 배치를 영역 가운데에 놓고, 넘치면 ValueError."""
    L, W = layout['block']['length'], layout['block']['width']
    gap, gap_v = gaps(layout)
    rows, cols = int(layout['rows']), int(layout['cols'])
    if rows < 1 or cols < 1:
        raise ValueError('rows, cols는 1 이상이어야 합니다')
    u0 = v0 = 0.0
    if area_size_uv is not None:
        eu, ev = grid_extent(layout)
        if eu > area_size_uv[0] + 1e-6 or ev > area_size_uv[1] + 1e-6:
            raise ValueError(f'배치 {eu:.1f} × {ev:.1f} mm 가 영역 {area_size_uv[0]:.1f} × {area_size_uv[1]:.1f} mm 를 넘습니다')
        u0, v0 = (area_size_uv[0] - eu) / 2, (area_size_uv[1] - ev) / 2
    offs = layout.get('probe_offsets_u', [0.0])
    for o in offs:
        if abs(o) > L / 2 - 5:
            raise ValueError(f'측정점 {o} 가 젠가 끝에서 5 mm 안쪽에 있어야 합니다')
    staggered = layout.get('pattern', 'grid') == 'staggered'
    numbering = layout.get('numbering', 'ui')
    cells = []
    for r in range(rows):
        shift = (L + gap) / 2 if staggered and r % 2 else 0.0
        for c in range(cols):
            cu = u0 + shift + c * (L + gap) + L / 2
            cv = v0 + r * (W + gap_v) + W / 2
            cid, nr, nc = cell_number(r, c, rows, cols, numbering)
            cells.append(Cell(cid, nr, nc, (cu, cv), [(cu + o, cv) for o in offs], r, c))
    return cells


def inspect_order(cells, cols):
    """줄마다 진행 방향을 바꾸는 순서 (이동 거리를 줄인다). 번호와 무관하게 위치(pr, pc) 기준."""
    out = []
    rows = sorted({c.pr for c in cells})
    for i, r in enumerate(rows):
        row = sorted((c for c in cells if c.pr == r), key=lambda c: c.pc)
        out += row if i % 2 == 0 else row[::-1]
    return out
