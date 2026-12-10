"""네 개의 평행 통로와 양 끝 연결로. 길이와 위치의 단위는 m다."""

LENGTH = 10.0
PITCH = 1.8
AISLE_Y = tuple((i - 1.5) * PITCH for i in range(4))
TURN_X = LENGTH / 2 + 0.28
LIFT_HEIGHTS = (0.10, 0.15, 0.20, 0.25)
DEFAULT_RACK_HEIGHT_M = 0.92
MAX_RACK_HEIGHT_M = 2.5
CARGO_LAYOUTS = ("centered", "overhang", "fall", "floor", "empty")
AISLE_COLORS = ("0.16 0.68 0.72", "0.93 0.62 0.18", "0.40 0.66 0.37", "0.46 0.52 0.84")


class RackHeightError(ValueError):
    """선반 높이가 장면 또는 허용 범위에 맞지 않는다."""


def cargo_position(height_m, layout, low, high, com_y):
    """외곽을 기준으로 중앙·돌출을 맞추고, 낙하 배치는 무게중심을 기준으로 잡는다."""
    x = -2.5 if layout in ("fall", "floor") else -1.65
    rack = 0 if layout == "fall" else len(AISLE_Y) // 2
    rack_y = AISLE_Y[0] + (rack - 0.5) * PITCH
    y = rack_y - (low[1] + high[1]) / 2
    if layout == "overhang":
        y = rack_y + 0.27 + 0.05 - high[1]
    elif layout == "fall":
        y = rack_y + 0.27 + 0.06 - com_y
    elif layout == "floor":
        y = AISLE_Y[0] - (low[1] + high[1]) / 2
    return x - (low[0] + high[0]) / 2, y, (0 if layout == "floor" else height_m) - low[2]


def warehouse_racks(height_m=DEFAULT_RACK_HEIGHT_M, cargo_layout="centered", *, pick_levels=None):
    if not 0 < height_m <= MAX_RACK_HEIGHT_M:
        raise RackHeightError(f"--rack-height-m must be greater than 0 and at most {MAX_RACK_HEIGHT_M:g} m")
    if cargo_layout not in CARGO_LAYOUTS:
        raise ValueError(f"unknown cargo layout: {cargo_layout}")
    scale = height_m / DEFAULT_RACK_HEIGHT_M
    # 선반을 높일 때는 단 사이의 간격만 넓히고 상자 높이와 선반판 두께는 보존한다.
    fit = min(1.0, scale)
    deck_half_thickness = 0.028 * fit
    top_underside = height_m - 2 * deck_half_thickness
    parts = []

    def box(x, y, z, hx, hy, hz, color, *, paint=False, name=""):
        collision = 'contype="0" conaffinity="0"' if paint else ""
        label = f'name="{name}"' if name else ""
        parts.append(f'<geom {label} type="box" pos="{x} {y} {z}" size="{hx} {hy} {hz}" '
                     f'rgba="{color} 1" {collision}/>')

    for lane, (y, color) in enumerate(zip(AISLE_Y, AISLE_COLORS), 1):
        for side in (-1, 1):
            box(0, y + side * 0.51, 0.001, LENGTH / 2, 0.018, 0.001, color, paint=True)
            box(side * LENGTH / 2, y, 0.002, 0.026, 0.53, 0.001, color, paint=True,
                name=f"lane_{lane}_{'west' if side < 0 else 'east'}")
        for x in range(-4, 5):
            box(x, y - 0.46, 0.002, 0.018, 0.05, 0.001, color, paint=True)
        # 중앙 승강 위치의 정지선과 서쪽 끝의 통로 번호(막대 수).
        box(0, y, 0.002, 0.022, 0.49, 0.001, color, paint=True)
        for i in range(lane):
            box(-LENGTH / 2 - 0.35, y + (i - (lane - 1) / 2) * 0.12,
                0.002, 0.13, 0.03, 0.001, color, paint=True)

    cargo_rack = 0 if cargo_layout == "fall" else len(AISLE_Y) // 2
    for rack in range(len(AISLE_Y) + 1):
        y = AISLE_Y[0] + (rack - 0.5) * PITCH
        parts.append(f'<body name="rack_{rack}" pos="0 {y} 0">')
        for x in (-4.5, -2.25, 0, 2.25, 4.5):
            for side in (-1, 1):
                box(x, side * 0.24, height_m / 2, 0.026, 0.025, height_m / 2, "0.16 0.27 0.34")
        box(0, 0, height_m - deck_half_thickness, 4.53, 0.27, deck_half_thickness,
            "0.28 0.37 0.41", name=f"rack_top_{rack}")
        if pick_levels is not None:
            for level, surface in enumerate(pick_levels, 1):
                box(0, 0, surface - 0.02, 4.53, 0.27, 0.02, "0.78 0.44 0.16", name=f"rack_{rack}_level_{level}")
            parts.append('</body>')
            continue
        for level in (0.22, 0.63):
            deck_z = level * scale
            box(0, 0, deck_z, 4.53, 0.27, deck_half_thickness, "0.78 0.44 0.16")
            box_bottom = deck_z + deck_half_thickness
            headroom = top_underside - box_bottom - 0.005 * fit
            for bay, x in enumerate((-3.8, -2.9, -1.65, -0.78, 0.72, 1.6, 2.9, 3.8)):
                if (bay + rack + int(level * 10)) % 4 == 0:
                    continue
                half_h = (0.09 + 0.023 * ((bay + rack) % 3)) * fit
                half_h = min(half_h, headroom / 2)
                color = ("0.65 0.47 0.30", "0.48 0.61 0.63", "0.78 0.66 0.48")[(rack + bay) % 3]
                box(x, 0, box_bottom + half_h, 0.26, 0.19, half_h, color)
        parts.append('</body>')
        if rack == cargo_rack and cargo_layout != "empty":
            # 상판 위 화물은 선반과 독립된 자유 강체다. 상자 크기는 선반 높이와 무관하다.
            half_height = 0.15
            x, cargo_y, z = cargo_position(height_m, cargo_layout,
                                          (-0.20, -0.15, -half_height), (0.20, 0.15, half_height), 0)
            parts.append(f'<body name="rack_top_cargo" pos="{x} {cargo_y} {z}">'
                         f'<freejoint/><geom name="rack_top_box" type="box" size="0.20 0.15 {half_height}" '
                         'mass="1" rgba="0.10 0.63 0.52 1"/></body>')
    return "\n".join(parts)
