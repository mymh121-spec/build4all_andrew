"""Standard carton packing in metres. Coordinates are relative to the loading deck centre."""

from dataclasses import dataclass
from itertools import combinations
from math import ceil

BOX_HALF = (0.080, 0.065)
GAP = 0.020
# Numerical contact tolerance for two resting carton footprints, in metres.
CONTACT_TOLERANCE = .0001
# The pallet is approached along X. At the cage the welded tool has turned the long side toward Y.
LONG_PITCH = 2 * BOX_HALF[0] + GAP
SHORT_PITCH = 2 * BOX_HALF[1] + GAP
LAYERS = 2
PALLET_CAPACITY = 6  # Three units of each example SKU, served from a single approach lane.
CAGE_COLUMNS = 4  # Leave the right-hand side clear for the side-mounted boom.
CAGE_ROWS = 4
CAGE_CAPACITY = CAGE_COLUMNS * CAGE_ROWS * LAYERS
PACKING_VERSION = 1


@dataclass(frozen=True)
class Slot:
    x: float
    y: float
    row: int
    column: int
    layer: int
    below: int | None  # Zero-based index of the supporting carton.
    sku: str | None = None


def load_plan(count, *, cage, legacy=False):
    """Fill each row from its base up; finish the rear row before starting a nearer row."""
    capacity = 4 if legacy else CAGE_CAPACITY if cage else PALLET_CAPACITY
    if not 0 <= count <= capacity:
        raise ValueError(f"P-01 capacity is {capacity} packages")
    if not count:
        return ()
    columns = min(CAGE_COLUMNS if cage else 3, count, max(2, ceil(count / LAYERS)))
    if legacy:
        columns = 2
    rows = ceil(count / (columns * LAYERS))
    slots = []
    for index in range(count):
        row, in_row = divmod(index, columns * LAYERS)
        layer, col = divmod(in_row, columns)
        if legacy:
            x, y = (-0.26, 0.02)[col], -0.05
        elif cage:
            x = -0.12 + (col - (columns - 1) / 2) * SHORT_PITCH
            y = -0.05 if rows == 1 else ((rows - 1) / 2 - row) * LONG_PITCH
        else:
            # The single robot approaches from smaller X, so place the farthest carton first.
            x, y = ((columns - 1) / 2 - col) * LONG_PITCH, -0.28
        slots.append(Slot(x, y, row, col, layer, index - columns if layer else None))
    return tuple(slots)


def available_slot(plan, placed, reserved):
    """Finish a layer before working above it, and finish a rear row before approaching the next."""
    group = None
    for i, slot in enumerate(plan):
        if i not in placed:
            if group is None:
                group = (slot.row, slot.layer)
            if (slot.row, slot.layer) != group:
                break
            if i not in reserved and (slot.below is None or slot.below in placed):
                return i
    return None


def packed_load_fits(model, data, deck, layer_geoms, inner_half_size):
    """Check measured, rotation-aware horizontal bounds before accepting or moving a load."""
    from cargo_model import projected_offsets
    import mujoco
    import numpy as np

    half_x, half_y = inner_half_size
    bounds = []
    for layer, geom in layer_geoms:
        x, y = data.geom_xpos[geom, :2] - data.geom_xpos[deck, :2]
        low, high = projected_offsets(model, geom, data.geom_xmat[geom].reshape(3, 3))
        dx, dy = max(-low[0], high[0]), max(-low[1], high[1])
        if abs(x) + dx > half_x or abs(y) + dy > half_y:
            return False
        bounds.append((layer, geom, x, y, dx, dy))
    for (layer, g, x, y, dx, dy), (other_layer, h, ox, oy, odx, ody) in combinations(bounds, 2):
        if layer != other_layer or abs(x - ox) >= dx + odx or abs(y - oy) >= dy + ody:
            continue
        if any(model.geom_type[i] != mujoco.mjtGeom.mjGEOM_BOX for i in (g, h)):
            return False
        # A tilted box projects to a polygon whose edges follow its projected local axes.
        # Its world-aligned bounding rectangle can overlap another one across a real gap.
        a, b = (data.geom_xmat[i].reshape(3, 3)[:2] for i in (g, h))
        delta = np.array([x - ox, y - oy])
        for ex, ey in np.concatenate((a.T, b.T)):
            if abs(ex) + abs(ey) < 1e-10:
                continue
            normal = np.array([-ey, ex])
            span = abs(normal @ a) @ model.geom_size[g] + abs(normal @ b) @ model.geom_size[h]
            if abs(normal @ delta) >= span - CONTACT_TOLERANCE * np.linalg.norm(normal):
                break
        else:
            return False
    return True
