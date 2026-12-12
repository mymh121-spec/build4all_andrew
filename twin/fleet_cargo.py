"""Fleet SKU dimensions, allowable stacking loads and deterministic mixed-order packing."""

from dataclasses import dataclass
import math
import re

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
    marker: int | None = None


PRODUCTS = {
    "PARTS": Package(.16, .13, .060, .24, (.18, .57, .72, 1), .30),
    "SUPPLIES": Package(.16, .13, .050, .16, (.90, .55, .23, 1), .25),
    "LONG_BOX": Package(.22, .12, .060, .28, (.75, .40, .24, 1), .32),
    "ROLL_TRAY": Package(.22, .16, .084, .22, (.20, .62, .52, 1), 0, "tray"),
    "BARE_ROLL": Package(.16, .052, .052, .11, (.16, .29, .20, 1), 0, "jaws"),
}
BUILTIN_MARKERS = {0: "PARTS", 1: "SUPPLIES", 2: "LONG_BOX", 3: "ROLL_TRAY", 4: "BARE_ROLL"}


def item_codes(catalog):
    return {**BUILTIN_MARKERS, **{p.marker: sku for sku, p in catalog.items() if p.marker is not None}}


def read_product(spec):
    if not isinstance(spec, dict) or not isinstance(spec.get("sku"), str) or not re.fullmatch(r"[A-Z][A-Z0-9_]{0,15}", spec["sku"]):
        raise ValueError("SKU는 영문 대문자로 시작하는 대문자·숫자·밑줄 1~16자입니다.")
    marker = spec.get("marker")
    if type(marker) is not int or not 5 <= marker <= 49 or spec.get("handling") != "box":
        raise ValueError("사용자 품목은 흡착 상자와 5~49번 품목 마커를 지원합니다.")
    values = []
    for field, low, high in (("length_m", .08, .22), ("width_m", .08, .16), ("height_m", .035, .09),
                             ("mass_kg", .08, .30), ("top_load_kg", 0, .30)):
        v = spec.get(field)
        if type(v) not in (float, int) or not low <= v <= high:
            raise ValueError(f"{field}: {low}~{high} 범위의 수를 입력하세요.")
        values.append(v)
    length, width, height, mass, top_load = values
    return Package(length, width, height, mass, (.52, .39, .68, 1), top_load, marker=marker)


MIXED_VERSION = 3


def packing_version(order):
    return MIXED_VERSION if any(k not in ("PARTS", "SUPPLIES") for k in order) else PACKING_VERSION


def cage_plan(order, version, catalog=PRODUCTS):
    count = sum(order.values())
    if version < 2:
        return load_plan(count, cage=True, legacy=not version)
    if not 0 < count <= CAGE_CAPACITY:
        raise ValueError("한 롤테이너에 담을 수 있는 최대 수량은 32개입니다.")
    rows = [[]]
    used = [0.0]
    for sku in sorted(order, key=lambda k: (-catalog[k].length, k)):
        item = catalog[sku]
        qty = order[sku]
        while qty:
            stack = min(qty, 2 if item.top_load >= item.mass else 1)
            # Include jaw withdrawal and the two chocks around a loose cylinder.
            width = max(item.width, .18) if item.handling == "jaws" else item.width
            candidates = range(len(rows)) if version >= 3 else [len(rows) - 1]
            idx = next((i for i in candidates if not rows[i] or used[i] + GAP + width <= .620000001), len(rows))
            if idx == len(rows):
                rows.append([])
                used.append(0.0)
            used[idx] += (GAP if rows[idx] else 0) + width
            rows[idx].append((sku, stack, width))
            qty -= stack
    depths = [max(ROLL_BAY_LENGTH if catalog[k].handling == "jaws" else catalog[k].length
                  for k, _, _ in row) for row in rows]
    depth = sum(depths) + (len(rows) - 1) * GAP
    if depth > .73 + 1e-9:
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


def payload_kg(order, catalog=PRODUCTS):
    """Total cargo only. A tray SKU already includes its contents."""
    return round(math.fsum(catalog[k].mass * qty for k, qty in order.items()), 12)


def check_load_limit(value):
    if type(value) not in (int, float) or not 0 < value < math.inf:
        raise ValueError("max_load_kg에는 0보다 큰 유한한 kg 값을 입력하세요.")
    return value


def split_carts(order, catalog=PRODUCTS, limit=CAGE_CAPACITY, *, max_load_kg=None):
    """Assign units to the first cage whose complete manifest still fits."""
    if not 1 <= limit <= CAGE_CAPACITY or not order:
        raise ValueError("카트당 수량 범위는 1~32입니다.")
    if any(sku not in catalog or type(qty) is not int or qty < 1 for sku, qty in order.items()):
        raise ValueError("품목과 수량을 확인하세요.")
    if max_load_kg is not None:
        check_load_limit(max_load_kg)
        for sku in order:
            if catalog[sku].mass > max_load_kg:
                raise ValueError(f"{sku} 1개({catalog[sku].mass:g} kg)가 카트 허용 하중 {max_load_kg:g} kg을 초과합니다.")

    def fits_load(part):
        return max_load_kg is None or payload_kg(part, catalog) <= max_load_kg

    try:
        if sum(order.values()) <= limit and fits_load(order):
            cage_plan(order, packing_version(order), catalog)
            return [dict(order)]
    except ValueError:
        pass
    carts = []
    for sku in sorted(order, key=lambda k: (-catalog[k].length, k)):
        for _ in range(order[sku]):
            for part in carts:
                if sum(part.values()) >= limit:
                    continue
                candidate = {**part, sku: part.get(sku, 0) + 1}
                if not fits_load(candidate):
                    continue
                try:
                    cage_plan(candidate, packing_version(candidate), catalog)
                except ValueError:
                    continue
                part.update(candidate)
                break
            else:
                cage_plan({sku: 1}, packing_version({sku: 1}), catalog)
                carts.append({sku: 1})
    return carts


def cart_label(route, number=0):
    return f"{route}-{number:02d}" if number else route


def next_pick(plan, placements, occupied, pending, rejected_sku, *, prefer_pending_order=False):
    if not plan[0].sku:
        slot = available_slot(plan, placements, occupied)
        unit = next((u for u in pending if u["sku"] != rejected_sku), pending[0])
        return slot, unit
    # Keep reservations on the same row and layer while another robot is placing cargo.
    active = occupied - set(placements)
    group = min(((plan[i].row, plan[i].layer) for i in active), default=None)
    available = {}
    pending_skus = {unit["sku"] for unit in pending}
    for i, slot in enumerate(plan):
        if group is not None and (slot.row, slot.layer) != group:
            continue
        if i in occupied or (slot.below is not None and slot.below not in placements):
            continue
        if slot.sku in pending_skus:
            available.setdefault(slot.sku, i)
            group = (slot.row, slot.layer)
    if not available:
        return None, None
    if prefer_pending_order:
        eligible = (unit["sku"] for unit in pending if unit["sku"] in available)
    else:
        eligible = iter(available)
    sku = next((sku for sku in eligible if sku != rejected_sku), next(iter(available)))
    return available[sku], next(unit for unit in pending if unit["sku"] == sku)
