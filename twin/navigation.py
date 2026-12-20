"""A* with oriented box footprints and feedback controllers for a tracked robot."""

import heapq
import itertools
import math
from dataclasses import dataclass

import numpy as np
from drive_model import DT, Drive

GRID = .25
MARGIN = .85
HEADROOM = .10
SPEED = .60
TURN = 1.6
CONTROLLERS = ("pid", "pursuit", "mpc")


@dataclass(frozen=True)
class Wall:
    x: float
    y: float
    hx: float
    hy: float
    yaw: float = 0.
    name: str = ""

    def local(self, p):
        dx, dy = p[0] - self.x, p[1] - self.y
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return c * dx + s * dy, c * dy - s * dx

    def blocks(self, p, q, margin):
        lo, hi = 0., 1.
        for a, b, size in zip(self.local(p), self.local(q), (self.hx, self.hy)):
            r = size + margin
            if abs(a - b) < 1e-10:
                if abs(a) > r:
                    return False
                continue
            u, v = (-r - a) / (b - a), (r - a) / (b - a)
            lo, hi = max(lo, min(u, v)), min(hi, max(u, v))
            if lo > hi:
                return False
        return True


def transit_height(model, data, robot, travel):
    """Highest world-space corner of any attached shape, including visual fittings."""
    ids = np.flatnonzero(model.body_rootid[model.geom_bodyid] == model.body(robot + "_base").id)
    bounds = model.geom_aabb[ids]
    vertical = data.geom_xmat[ids, 6:9]
    top = data.geom_xpos[ids, 2] + np.sum(
        vertical * bounds[:, :3] + np.abs(vertical) * bounds[:, 3:], axis=1)
    # A route may be requested just before the lift has reached travel position.
    rise = max(0., *(travel - data.joint(robot + "_" + axis).qpos[0] for axis in ("lift", "mast")))
    return float(np.max(top) + rise)


def scene_walls(scene, height=2.):
    walls = []
    for fixture in scene.get("fixtures", []):
        x, y, z = fixture["center_m"]
        w, d, h = fixture["size_m"]
        if z - h/2 <= height and z + h/2 >= 0:
            walls.append(Wall(x, y, w/2, d/2, math.radians(fixture["yaw_deg"]), fixture["name"]))
    return walls


def plan(start, goal, walls, bounds=(-5., -5., 5., 5.), margin=MARGIN):
    """Return exact endpoints. Check swept segments, including grid connectors."""
    start, goal = tuple(start), tuple(goal)

    def visible(p, q):
        return not any(w.blocks(p, q, margin) for w in walls)

    def inside(p):
        return bounds[0] <= p[0] <= bounds[2] and bounds[1] <= p[1] <= bounds[3]

    if not all(inside(p) and visible(p, p) for p in (start, goal)):
        return []
    if visible(start, goal):
        return [start, goal]
    queue, previous, cost = [(math.dist(start, goal), 0., start)], {}, {start: 0.}
    while queue:
        _, g, p = heapq.heappop(queue)
        if g != cost[p]:
            continue
        if math.dist(p, goal) <= GRID * 1.5 and visible(p, goal):
            route = [goal, p]
            while p != start:
                p = previous[p]
                route.append(p)
            result = [start]
            route.pop()
            while route:
                idx = next(i for i, q in enumerate(route) if visible(result[-1], q))
                result.append(route[idx])
                del route[idx:]
            return result
        x, y = (round(z / GRID) for z in p)
        for i in range(x - 1, x + 2):
            for j in range(y - 1, y + 2):
                q = i * GRID, j * GRID
                new = g + math.dist(p, q)
                if inside(q) and new < cost.get(q, math.inf) and visible(p, q):
                    cost[q], previous[q] = new, p
                    heapq.heappush(queue, (new + math.dist(q, goal), new, q))
    return []


def projection(pos, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    t = ((pos[0] - a[0]) * dx + (pos[1] - a[1]) * dy) / max(1e-12, dx*dx + dy*dy)
    t = max(0., min(t, 1.))
    return a[0] + t*dx, a[1] + t*dy


def ahead(path, length):
    for a, b in itertools.pairwise(path):
        gap = math.dist(a, b)
        if gap > length:
            return a[0] + (b[0]-a[0])*length/gap, a[1] + (b[1]-a[1])*length/gap
        length -= gap
    return path[-1]


def reserved(pos, priority_path, radius=1.6):
    return any(math.dist(pos, projection(pos, a, b)) < radius
               for a, b in itertools.pairwise(priority_path))


class Tracker:
    def __init__(self, method, path, model=None):
        if method not in CONTROLLERS or len(path) < 2:
            raise ValueError("제어기 또는 경로를 확인하세요.")
        self.method, self.path, self.model = method, path, model or Drive()
        self.i = 0
        self.integral = self.last = 0.

    def remaining(self, pos):
        while self.i < len(self.path)-2 and math.dist(pos, self.path[self.i+1]) < .32:
            self.i += 1
        a, b = self.path[self.i:self.i+2]
        return [projection(pos, a, b), *self.path[self.i+1:]]

    def command(self, state, path):
        x, y, yaw = state[:3]
        distance = math.dist((x, y), path[-1])
        tx, ty = ahead(path, .50)
        error = math.remainder(math.atan2(ty-y, tx-x) - yaw, math.tau)
        speed = min(SPEED, 1.6*distance) * max(0., math.cos(error)) ** 2
        if self.method == "pid":
            self.integral = max(-.5, min(.5, self.integral + error*DT))
            derivative = math.remainder(error - self.last, math.tau) / DT
            self.last = error
            turn = 4.4*error + .35*self.integral + .12*derivative
        elif self.method == "pursuit":
            turn = 2*speed * math.sin(error) / max(.12, math.dist((x, y), (tx, ty)))
            if abs(error) > .65:
                turn = 3.*error
        else:
            return self.mpc(state, path)
        return speed, max(-TURN, min(TURN, turn))

    def mpc(self, state, path):
        # Constant-input shooting, eight prediction steps. Apply only the first
        # control interval, then solve again from the measured state.
        x, y, yaw, v, w = state
        vs = np.repeat([0., .1, .25, .425, SPEED], 17)
        ws = np.tile(np.linspace(-TURN, TURN, 17), 5)
        cost = .005*ws**2 + .015*(vs - v)**2
        for step in range(1, 9):
            v = self.model.speed.predict(v, vs, .1)
            w = self.model.yaw.predict(w, ws, .1)
            yaw = yaw + w*.1
            x, y = x + v*np.cos(yaw)*.1, y + v*np.sin(yaw)*.1
            tx, ty = ahead(path, SPEED*.1*step)
            cost += (tx - x)**2 + (ty - y)**2
        best = int(np.argmin(cost))
        return float(vs[best]), float(ws[best])
