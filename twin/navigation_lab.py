"""두 로봇이 교차하는 코스에서 주행 제어와 동적 경로 재계획을 비교한다."""

import argparse
import json
import math
from dataclasses import asdict
from pathlib import Path

import mujoco
import numpy as np
from drive_model import DT, Chassis, Drive, course, read_model
from navigation import CONTROLLERS, Tracker, Wall, ahead, plan, reserved, scene_walls
from navigation_plot import comparison_svg
from scene_assets import read_scene
from simulation import check_state, step_budget

STARTS = ((-3.5, 0., 0.), (0., -3.5, math.pi/2))
GOALS = ((3.5, 0.), (0., 3.5))
STATIC = Wall(1.75, .15, .22, .47)
DYNAMIC = Wall(-1.35, -.12, .20, .38)


def experiment(method, drive=None, *, timeout=45., scene=None):
    walls = [STATIC, *scene_walls(scene or {})]
    obstacles = [(w.x, w.y, w.hx, w.hy) for w in [*walls, DYNAMIC]]
    model = course(STARTS, obstacles)
    d = mujoco.MjData(model)
    for i, wall in enumerate(walls):
        d.mocap_quat[i] = [math.cos(wall.yaw/2), 0, 0, math.sin(wall.yaw/2)]
    d.mocap_pos[-1, 2] = 10.
    bases = [Chassis(model, d, i) for i in (1, 2)]
    roots = model.body_rootid[model.geom_bodyid]
    robot_ids = [b.body.id for b in bases]
    owner = np.zeros(model.ngeom, dtype=int)
    for i, rid in enumerate(robot_ids, 1):
        owner[roots == rid] = i
    for i in range(len(obstacles)):
        owner[model.geom(f"wall{i}").id] = 3
    trackers, events, errors, trace = [], [], [], []
    waited = travel = 0.
    minimum = float("inf")
    elapsed, status = 0., "timeout"
    arrived = [None, None]
    steps = round(DT / model.opt.timestep)
    mujoco.mj_forward(model, d)
    prev = [start[:2] for start in STARTS]
    ticks = step_budget(timeout, DT)
    for tick in range(ticks + 1):
        elapsed = round(tick * DT, 4)
        states = [b.state() for b in bases]
        positions = [s[:2] for s in states]
        travel += sum(math.dist(p, q) for p, q in zip(prev, positions))
        prev = positions
        minimum = min(minimum, math.dist(*positions))
        if minimum < 1.2:
            status = "separation_stop"
            break
        if tick == 24:
            walls.append(DYNAMIC)
            d.mocap_pos[-1, 2] = 1.
            mujoco.mj_forward(model, d)
        if tick in (0, 24):
            routes = [plan(p, q, walls) for p, q in zip(positions, GOALS)]
            events.append({"t_s": elapsed, "reason": "new_wall" if tick else "start", "paths": routes})
            if not all(routes):
                status = "no_route"
                break
            trackers = [Tracker(method, route, drive) for route in routes]
        paths = [c.remaining(p) for c, p in zip(trackers, positions)]
        # R1 owns its remaining route. R2 checks its next half metre before advancing.
        waiting = arrived[0] is None and reserved(ahead(paths[1], .5), [positions[0], *paths[0]])
        if tick % 4 == 0:
            trace.append({"t_s": elapsed, "xy": positions, "yield": waiting})
        if tick == ticks:
            break
        for i, (base, state, path, tracker) in enumerate(zip(bases, states, paths, trackers)):
            gap = math.dist(positions[i], GOALS[i])
            if gap < .10:
                if abs(state[3]) < .035 and abs(state[4]) < .08:
                    if arrived[i] is None:
                        arrived[i] = elapsed
                else:
                    arrived[i] = None
                base.command(0, 0)
            elif i == 1 and waiting:
                arrived[i] = None
                waited += DT
                base.command(0, 0)
            else:
                arrived[i] = None
                errors.append(math.dist(positions[i], path[0]))
                base.command(*tracker.command(state, path))
        if all(t is not None for t in arrived):
            status = "passed"
            break
        for _ in range(steps):
            mujoco.mj_step(model, d)
            pairs = owner[d.contact.geom]
            if np.any((pairs[:, 0] != pairs[:, 1]) & (pairs.min(axis=1) > 0)):
                status, elapsed = "contact", round(d.time, 4)
                break
        if status == "contact":
            break
        mujoco.mj_forward(model, d)
        try:
            check_state(d)
        except FloatingPointError:
            status = "simulation_error"
            break
    for base in bases:
        base.command(0, 0)
    return {"controller": method, "result": status, "elapsed_s": elapsed, "arrived_s": arrived,
            "min_center_distance_m": round(minimum, 3), "yield_s": round(waited, 3),
            "travel_m": round(travel, 3), "tracking_rmse_m": round(math.sqrt(np.mean(np.square(errors))), 4)
            if errors else None, "events": events, "trace": trace}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--controller", choices=(*CONTROLLERS, "all"), default="all")
    parser.add_argument("--model", type=Path, help="drive_model.py가 만든 MPC 예측 모델")
    parser.add_argument("--scene", type=Path, help="코스에 추가할 고정물 JSON")
    parser.add_argument("--timeout", type=float, default=45.)
    parser.add_argument("--output", type=Path, default=Path("real2sim-local/navigation.json"))
    parser.add_argument("--svg", type=Path, help="경로와 로봇 간격 비교 그림")
    args = parser.parse_args()
    if not DT <= args.timeout < math.inf:
        parser.error("시험 제한 시간을 확인하세요.")
    if args.output.resolve() in {p.resolve() for p in (args.scene, args.model) if p}:
        parser.error("입력과 출력 파일을 구분하세요.")
    if args.svg and (args.svg.suffix.lower() != ".svg" or args.svg.resolve() in
                     {p.resolve() for p in (args.scene, args.model, args.output) if p}):
        parser.error("별도 .svg 경로를 지정하세요.")
    try:
        model = read_model(args.model) if args.model else Drive()
        scene = read_scene(args.scene) if args.scene else None
        rows = []
        for method in CONTROLLERS if args.controller == "all" else [args.controller]:
            row = experiment(method, model, scene=scene, timeout=args.timeout)
            print({k: v for k, v in row.items() if k not in ("events", "trace")}, flush=True)
            rows.append(row)
        args.output.parent.mkdir(parents=True, exist_ok=True)
        walls = [STATIC, *scene_walls(scene or {}), DYNAMIC]
        report = {"mujoco": mujoco.__version__, "mpc_model": asdict(model), "trials": rows,
                  "obstacles": [asdict(wall) for wall in walls]}
        args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
        if args.svg:
            args.svg.parent.mkdir(parents=True, exist_ok=True)
            args.svg.write_text(comparison_svg(rows, walls), encoding="utf-8")
        return int(any(r["result"] != "passed" for r in rows))
    except (OSError, ValueError, TypeError, KeyError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    raise SystemExit(main())
