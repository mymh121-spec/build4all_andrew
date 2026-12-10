"""Fleet SKU dimensions, allowable stacking loads and deterministic mixed-order packing."""

from dataclasses import dataclass

from packing import CAGE_CAPACITY, GAP, PACKING_VERSION, Slot, available_slot, load_plan

ROLL_BAY_LENGTH = .21  # Includes both fixed end stops and the release tolerance.


@dataclass(frozen=True)
class Package:
    length: float
    width: float
    height: float
    mass: float
    color: tuple
    top_load: float
    handling: str = "box"


PRODUCTS = {
    "PARTS": Package(.16, .13, .060, .24, (.18, .57, .72, 1), .30),
    "SUPPLIES": Package(.16, .13, .050, .16, (.90, .55, .23, 1), .25),
    "LONG_BOX": Package(.22, .12, .060, .28, (.75, .40, .24, 1), .32),
    "ROLL_TRAY": Package(.22, .16, .084, .22, (.20, .62, .52, 1), 0, "tray"),
    "BARE_ROLL": Package(.16, .052, .052, .11, (.16, .29, .20, 1), 0, "jaws"),
}
MIXED_VERSION = 2


def packing_version(order):
    return MIXED_VERSION if any(k not in ("PARTS", "SUPPLIES") for k in order) else PACKING_VERSION


def cage_plan(order, version):
    count = sum(order.values())
    if version != MIXED_VERSION:
        return load_plan(count, cage=True, legacy=not version)
    if not 0 < count <= CAGE_CAPACITY:
        raise ValueError("한 롤테이너에 담을 수 있는 최대 수량은 32개입니다.")
    rows = [[]]
    used_width = 0.0
    for sku in sorted(order, key=lambda k: (-PRODUCTS[k].length, k)):
        item = PRODUCTS[sku]
        qty = order[sku]
        while qty:
            stack = min(qty, 2 if item.top_load >= item.mass else 1)
            # Include jaw withdrawal and the two chocks around a loose cylinder.
            width = max(item.width, .18) if item.handling == "jaws" else item.width
            if rows[-1] and used_width + GAP + width > .62:
                rows.append([])
                used_width = 0.0
            used_width += (GAP if rows[-1] else 0) + width
            rows[-1].append((sku, stack, width))
            qty -= stack
    depths = [max(ROLL_BAY_LENGTH if PRODUCTS[k].handling == "jaws" else PRODUCTS[k].length
                  for k, _, _ in row) for row in rows]
    depth = sum(depths) + (len(rows) - 1) * GAP
    if depth > .73:
        raise ValueError("화물 치수와 적층 제한을 적용하면 롤테이너 적재 공간을 초과합니다.")
    slots = []
    back = depth / 2 if len(rows) > 1 else depths[0] / 2 - .05
    for row_id, (row, row_depth) in enumerate(zip(rows, depths)):
        x = -.12 - (sum(w for _, _, w in row) + GAP * (len(row) - 1)) / 2
        upper = []
        for col, (sku, stack, width) in enumerate(row):
            cx, cy = x + width / 2, back - row_depth / 2
            if stack == 2:
                upper.append(Slot(cx, cy, row_id, col, 1, len(slots), sku))
            slots.append(Slot(cx, cy, row_id, col, 0, None, sku))
            x += width + GAP
        slots.extend(upper)
        back -= row_depth + GAP
    return tuple(slots)


def next_pick(plan, placements, occupied, pending, rejected_sku):
    if not plan[0].sku:
        slot = available_slot(plan, placements, occupied)
        unit = next((u for u in pending if u["sku"] != rejected_sku), pending[0])
        return slot, unit
    # Keep reservations on the same row and layer while another robot is placing cargo.
    active = occupied - set(placements)
    group = min(((plan[i].row, plan[i].layer) for i in active), default=None)
    fallback = (None, None)
    for i, slot in enumerate(plan):
        if group is not None and (slot.row, slot.layer) != group:
            continue
        if i in occupied or (slot.below is not None and slot.below not in placements):
            continue
        unit = next((u for u in pending if u["sku"] == slot.sku), None)
        if unit is not None:
            if slot.sku != rejected_sku:
                return i, unit
            if fallback[0] is None:
                fallback = (i, unit)
                group = (slot.row, slot.layer)
    return fallback
