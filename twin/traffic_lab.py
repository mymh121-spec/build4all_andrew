"""통로를 격자화한 물류 계획 시험. 한 칸 이동에 모의 1초를 쓴다."""
import argparse
from hashlib import sha256
import heapq
import json
from pathlib import Path
import random
import re

WIDTH, HEIGHT = 22, 12
RACKS = {y * WIDTH + x for y in (2, 4, 6, 8) for x in range(1, 21) if x % 5}
ROAD = set(range(WIDTH, HEIGHT * WIDTH)) - RACKS
PICKS = sorted(c - WIDTH for c in RACKS)
DOCKS = {"A": 11 * WIDTH + 3, "B": 11 * WIDTH + 18}
PACKABLE = ("PARTS", "SUPPLIES", "LONG_BOX", "ROLL_TRAY")
STEPS = (1, -1, WIDTH, -WIDTH, 0)
HORIZON = 65


def distance(a, b):
    return abs(a % WIDTH - b % WIDTH) + abs(a // WIDTH - b // WIDTH)


def path(start, goal, tick, busy, edges, closed, method="astar", horizon=HORIZON):
    """시각과 칸을 함께 탐색한다. 정지, 교차로 대기, 정면 맞교환 금지를 포함한다."""
    if method not in ("astar", "dijkstra"):
        raise ValueError("경로 탐색 방식을 확인하세요.")
    queue = [(0, 0, start)]
    parent = {(start, 0): None}
    visited = 0
    while queue:
        _, cost, cell = heapq.heappop(queue)
        visited += 1
        if cell == goal:
            result = []
            while cost:
                result.append(cell)
                cell, cost = parent[cell, cost]
            return result[::-1], visited
        if cost >= horizon:
            continue
        t = tick + cost + 1
        for step in STEPS:
            nxt = cell + step
            if nxt not in ROAD and nxt not in (start, goal):
                continue
            if abs(nxt % WIDTH - cell % WIDTH) > 1 or (nxt, cost + 1) in parent:
                continue
            if ((t, nxt) in busy or (t, nxt, cell) in edges or
                    any(c == nxt and lo <= t < hi for c, lo, hi in closed)):
                continue
            parent[nxt, cost + 1] = (cell, cost)
            h = distance(nxt, goal) if method == "astar" else 0
            heapq.heappush(queue, (cost + 1 + h, cost + 1, nxt))
    return None, visited


def reserve(robots, tick):
    busy, edges = set(), set()
    for r in robots:
        cell = r["cell"]
        for t, nxt in enumerate(r["route"], tick + 1):
            if (t, nxt) in busy or (t, nxt, cell) in edges:
                raise ValueError("경로 예약 충돌")
            busy.add((t, nxt))
            edges.add((t, cell, nxt))
            cell = nxt
    return busy, edges


def digest(data):
    return sha256(json.dumps(data, sort_keys=True, separators=(",", ":"),
                             allow_nan=False).encode()).hexdigest()


def checkpoint(state, file):
    file = Path(file)
    temp = file.with_name(file.name + ".tmp")
    temp.write_text(json.dumps(dict(version=1, checksum=digest(state), state=state),
                               allow_nan=False), encoding="utf8")
    temp.replace(file)


def restore(file):
    record = json.loads(Path(file).read_text(encoding="utf8"))
    if record.get("version") != 1 or digest(record["state"]) != record.get("checksum"):
        raise ValueError("체크포인트 버전 또는 체크섬 오류")
    state = record["state"]
    reserve(state["robots"], state["tick"])
    return state


def add_order(s, order):
    key, pick, dock = order.get("id"), order.get("pick"), order.get("dock")
    if (not isinstance(key, str) or not re.fullmatch(r"[A-Za-z0-9_-]{1,48}", key)
            or type(pick) is not int or pick not in PICKS or dock not in ("A", "B")):
        raise ValueError("주문 번호, 선반 위치 또는 목적지가 잘못되었습니다.")
    sku = order.get("sku", PACKABLE[PICKS.index(pick) % len(PACKABLE)])
    if sku not in PACKABLE:
        raise ValueError("모의 카트가 지원하는 품목을 선택하세요.")
    info = dict(id=key, pick=pick, dock=dock, sku=sku)
    if key in s["orders"]:
        if s["orders"][key] != info:
            raise ValueError("같은 번호의 주문 내용이 다릅니다.")
        return False
    s["orders"][key] = info
    s["pending"].append(key)
    return True


def create(robots=5, orders=30, seed=42, policy="joint", method="astar", faults=True):
    if not 1 <= robots <= 20 or orders < 0 or policy not in ("queue", "nearest", "joint"):
        raise ValueError("로봇 수, 주문 수, 배차 방식을 확인하세요.")
    if method not in ("dijkstra", "astar"):
        raise ValueError("경로 탐색 방식을 확인하세요.")
    s = dict(tick=0, seed=seed, policy=policy, method=method, faults=faults,
             robots=[dict(home=i, cell=i, job=None, route=[], energy=1000, charging=False,
                          motor=0, alerts=[], wait=0, charge=0, moves=0, jobs=0)
                     for i in range(1, robots+1)], orders={}, pending=[], done={}, closed=[],
             events=[], stalls=0, retries=0, expanded=0, heat={}, status="running",
             detection=dict(tp=0, fp=0, tn=0, fn=0))
    rng = random.Random(seed)
    for i in range(orders):
        add_order(s, dict(id=f"O{i+1}", pick=rng.choice(PICKS), dock=rng.choice(("A", "B"))))
    return s


def close_road(s, cell, duration):
    """예약된 로봇의 통과를 보장한 뒤 진입을 막는다."""
    if cell not in ROAD or not 1 <= duration <= 600:
        raise ValueError("차단할 통로와 기간을 확인하세요.")
    busy, _ = reserve(s["robots"], s["tick"])
    start = max((t for t, c in busy if c == cell), default=s["tick"]) + 1
    closure = [cell, start, start + duration]
    s["closed"].append(closure)
    s["events"].append(closure)
    return closure


def match(s, free):
    # 오래된 주문부터 한 묶음씩 고려해 먼 선반의 무한 대기를 막는다.
    jobs = s["pending"][:len(free)]
    if not jobs:
        return []
    if s["policy"] == "queue":
        return list(zip(free, jobs))
    costs = [[distance(robot["cell"], s["orders"][key]["pick"]) for key in jobs] for robot in free]
    if s["policy"] == "nearest":
        chosen = []
        available = list(range(len(jobs)))
        for r, row in zip(free, costs):
            j = min(available, key=row.__getitem__)
            chosen.append((r, jobs[j]))
            available.remove(j)
            if not available:
                break
        return chosen
    from optimization import assign
    return [(free[i], jobs[j]) for i, j in assign(costs)]


def dispatch(s, free):
    if not free or not s["pending"]:
        return
    busy, edges = reserve(s["robots"], s["tick"])
    for r, key in match(s, free):
        order = s["orders"][key]
        route = []
        cell = r["cell"]
        for goal in (order["pick"], DOCKS[order["dock"]], r["home"]):
            leg, expanded = path(cell, goal, s["tick"] + len(route), busy, edges, s["closed"], s["method"])
            s["expanded"] += expanded
            if leg is None:
                s["retries"] += 1
                r["wait"] += 1
                break
            route.extend(leg)
            cell = goal
        else:
            # 전 구간을 확보한 로봇만 출발한다. 복귀할 때까지 전용 충전칸을 공유하지 않는다.
            r.update(route=route, job=key)
            s["pending"].remove(key)
            new_busy, new_edges = reserve([r], s["tick"])
            busy.update(new_busy)
            edges.update(new_edges)


def monitor(s, robot, moved):
    """합성 센서 신호와 주입 정답을 분리해 초 단위 탐지 혼동행렬을 계산한다."""
    t, i = s["tick"], robot["home"]
    noise = ((t * 31 + i * 67 + s["seed"]) % 11) - 5
    wear = s["faults"] and i == 1 and 30 <= t % 300 < 65
    drain = s["faults"] and i == 2 and 80 <= t % 300 < 110
    current = 50 + 35 * moved + noise + 32 * wear
    loss = 2 * moved + 3 * drain
    robot["motor"] = round(.8 * robot["motor"] + .2 * (current - 50 - 35 * moved), 3)
    robot["current"] = current
    robot["energy"] -= loss
    robot["alerts"] = []
    for label, flag, truth in (("motor", robot["motor"] > 16, wear),
                               ("battery", loss - 2 * moved > 2, drain)):
        if flag:
            robot["alerts"].append(label)
        s["detection"][("t" if flag == truth else "f") + ("p" if flag else "n")] += 1


def finished(s):
    return not s["pending"] and all(r["job"] is None for r in s["robots"])


def step(s):
    if s["status"] != "running" or finished(s):
        return
    tick = s["tick"]
    s["closed"] = [e for e in s["closed"] if e[2] > tick]
    if tick % 120 == 4:
        close_road(s, WIDTH * 5 + (5 if tick % 240 == 4 else 15), 36)
    free = []
    for r in s["robots"]:
        if not r["job"]:
            if r["energy"] < 500:
                r["charging"] = True
            if r["charging"]:
                r["energy"] = min(1000, r["energy"] + 24)
                r["charge"] += 1
                r["charging"] = r["energy"] < 1000
            else:
                free.append(r)
    dispatch(s, free)
    destinations, traversed = set(), set()
    progress = False
    for r in s["robots"]:
        cell = r["cell"]
        nxt = r["route"][0] if r["route"] else cell
        if (nxt in destinations or (nxt, cell) in traversed or distance(nxt, cell) > 1
                or any(c == nxt and a <= tick + 1 < b for c, a, b in s["closed"])):
            raise RuntimeError("충돌 또는 차단 구간 진입")
        destinations.add(nxt)
        traversed.add((cell, nxt))
    for r in s["robots"]:
        cell = r["cell"]
        if r["route"]:
            progress = True
            nxt = r["route"].pop(0)
            r["cell"] = nxt
            r["moves"] += int(nxt != cell)
            if nxt == cell:
                r["wait"] += 1
                key = str(nxt)
                s["heat"][key] = s["heat"].get(key, 0) + 1
            if not r["route"]:
                if nxt != r["home"] or r["job"] in s["done"]:
                    raise RuntimeError("작업 중복 또는 복귀 누락")
                s["done"][r["job"]] = tick + 1
                r["jobs"] += 1
                r["job"] = None
        monitor(s, r, r["cell"] != cell)
        if r["energy"] < 0:
            s["status"] = "battery_depleted"
    s["tick"] += 1
    s["stalls"] = 0 if progress or any(r["charging"] for r in s["robots"]) else s["stalls"] + 1
    if s["stalls"] >= 30:
        s["status"] = "deadlock"


def run(s, budget=100000):
    for _ in range(budget):
        if finished(s) or s["status"] != "running":
            break
        step(s)
    return metrics(s)


def metrics(s):
    robots, t, n = s["robots"], s["tick"], len(s["done"])
    top = sorted(s["heat"].items(), key=lambda pair: (-pair[1], pair[0]))[:3]
    return dict(result="completed" if finished(s) and s["status"] == "running" else s["status"],
                tick=t, robots=len(robots), orders=len(s["orders"]), completed=n,
                per_hour=round(n * 3600 / max(1, t), 2), wait_s=sum(r["wait"] for r in robots),
                charge_s=sum(r["charge"] for r in robots), retries=s["retries"], bottlenecks=top,
                closures=len(s["events"]), expanded=s["expanded"], detection=s["detection"])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robots", type=int, default=5)
    parser.add_argument("--orders", type=int, default=100)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--policy", choices=["queue", "nearest", "joint"], default="joint")
    parser.add_argument("--method", choices=["astar", "dijkstra"], default="astar")
    parser.add_argument("--resume", type=Path)
    parser.add_argument("--save", type=Path)
    parser.add_argument("--steps", type=int, default=100000)
    args = parser.parse_args()
    state = restore(args.resume) if args.resume else create(args.robots, args.orders, args.seed, args.policy, args.method)
    report = run(state, args.steps)
    if args.save:
        checkpoint(state, args.save)
    print(json.dumps(report, indent=2))
    raise SystemExit(0 if report["result"] == "completed" or
                     (args.save and report["result"] == "running") else 1)
