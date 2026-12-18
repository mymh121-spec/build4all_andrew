"""Discrete assignment and upright, two-level cart packing for planning experiments."""
from ortools.graph.python import linear_sum_assignment
from ortools.sat.python import cp_model

from fleet_cargo import PRODUCTS


def assign(costs):
    """Max-cardinality rectangular matching. Inputs are nonnegative integer costs."""
    if not costs or not costs[0]:
        return []
    rows, cols = len(costs), len(costs[0])
    size = max(rows, cols)
    solver = linear_sum_assignment.SimpleLinearSumAssignment()
    for i in range(size):
        for j in range(size):
            solver.add_arc_with_cost(i, j, costs[i][j] if i < rows and j < cols else 0)
    if solver.solve() != solver.OPTIMAL:
        raise ValueError("No assignment")
    return [(i, solver.right_mate(i)) for i in range(rows) if solver.right_mate(i) < cols]


def pack(items, limit_g, size=(480, 380, 180), seconds=5):
    """Minimize cart count. Each input is (unique ID, SKU, route). Dimensions in mm."""
    if not 1 <= len(items) <= 20 or len({item[0] for item in items}) != len(items):
        raise ValueError("Expected 1–20 unique boxes")
    if any(sku not in PRODUCTS or route not in ("A", "B") for _, sku, route in items):
        raise ValueError("Unknown product or destination")
    packages = [PRODUCTS[sku] for _, sku, _ in items]
    if any(p.handling == "jaws" for p in packages):
        raise ValueError("A bare cylinder requires a chock. Use ROLL_TRAY for this planner.")
    dims = [[round(v * 1000) for v in (p.length, p.width, p.height)] for p in packages]
    mass = [round(p.mass * 1000) for p in packages]
    n = len(items)
    m = cp_model.CpModel()
    count = m.new_int_var(1, n, "carts")
    slot = [m.new_int_var(0, i, f"cart{i}") for i in range(n)]
    xyz = [[m.new_int_var(0, max(0, b - d), f"p{i}_{a}") for a, (b, d) in enumerate(zip(size, dims[i]))]
           for i in range(n)]
    for c in range(n):
        on = [m.new_bool_var(f"on_{c}_{i}") for i in range(n)]
        for i, flag in enumerate(on):
            m.add(slot[i] == c).only_enforce_if(flag)
            m.add(slot[i] != c).only_enforce_if(~flag)
        m.add(sum(w * flag for w, flag in zip(mass, on)) <= limit_g)
    for i in range(n):
        m.add(slot[i] < count)
        for a in range(3):
            m.add(xyz[i][a] + dims[i][a] <= size[a])
        floor = m.new_bool_var(f"floor{i}")
        m.add(xyz[i][2] == 0).only_enforce_if(floor)
        supports = [floor]
        for j in range(n):
            if (i == j or mass[i] > round(packages[j].top_load * 1000)
                    or dims[i][:2] != dims[j][:2] or items[i][2] != items[j][2]):
                continue
            below = m.new_bool_var(f"support_{i}_{j}")
            supports.append(below)
            m.add(slot[i] == slot[j]).only_enforce_if(below)
            m.add(xyz[j][2] == 0).only_enforce_if(below)
            m.add(xyz[i][2] == dims[j][2]).only_enforce_if(below)
            for a in range(2):
                m.add(xyz[i][a] == xyz[j][a]).only_enforce_if(below)
        m.add_exactly_one(supports)
        for j in range(i):
            if items[i][2] != items[j][2]:
                m.add(slot[i] != slot[j])
                continue
            other = m.new_bool_var(f"apart_{i}_{j}")
            m.add(slot[i] != slot[j]).only_enforce_if(other)
            alternatives = [other]
            for a in range(3):
                for l, r in ((i, j), (j, i)):
                    flag = m.new_bool_var(f"before_{a}_{l}_{r}")
                    alternatives.append(flag)
                    m.add(xyz[l][a] + dims[l][a] <= xyz[r][a]).only_enforce_if(flag)
            m.add_bool_or(alternatives)
    m.minimize(count)
    solver = cp_model.CpSolver()
    solver.parameters.num_search_workers = 1
    solver.parameters.max_time_in_seconds = seconds
    status = solver.solve(m)
    if status not in (cp_model.OPTIMAL, cp_model.FEASIBLE):
        raise ValueError(solver.status_name(status))
    return dict(status=solver.status_name(status), carts=solver.value(count), placements=[
        dict(id=u, sku=sku, route=route, cart=solver.value(slot[i]), grams=mass[i],
             mm=[solver.value(v) for v in xyz[i]], size=dims[i])
        for i, (u, sku, route) in enumerate(items)])


if __name__ == "__main__":
    import json
    print(json.dumps(pack([(i, sku, "A") for i, sku in enumerate(
        ["PARTS", "SUPPLIES", "LONG_BOX", "ROLL_TRAY", "PARTS", "SUPPLIES"])], 800), indent=2))
