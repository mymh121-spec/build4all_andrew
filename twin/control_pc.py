"""PC-01 관제 실습. 두 로봇의 출고와 지게차 두 대의 입고를 같은 창고에서 실행한다."""

import argparse
import json
import sqlite3
import time
from collections import Counter
from contextlib import closing, nullcontext
from pathlib import Path
from queue import SimpleQueue

import mujoco
import numpy as np
import pallets
from outbound import Blocked, TARE, Yard
from dock import Trip, settings
from fleet import run
from fleet_cargo import PRODUCTS, payload_kg
from fleet_scene import build_fleet
from forklifts import BAY, LANE_Y, TARE_KG, TRUCKS, ZONE, Forklift
from sector_stock import SECTORS

SAMPLE = Path(__file__).resolve().parents[1] / "examples" / "control-pc.json"
ROBOTS = ("R1", "R2")
MODES = ("stage-cart", "stage-pallet", "receive", "dispatch", "cycle", "status")
VIEWS = (
    ((1.85, -1.7, .8), 18.2, 90, -54),
    ((0, LANE_Y, .87), 14., 90, -29),
    ((4.6, .1, .75), 15.5, 90, -65),
    ((3.45, -7.6, 1.23), 3.25, 94, -14),
)


def load_plan(path):
    return validate(json.loads(path.read_text(encoding="utf-8-sig")))


def validate(plan):
    if not isinstance(plan, dict) or set(plan) - {"pallet_units", "dock"} != {"picks", "destination", "forklift_loads_kg", "first"}:
        raise ValueError("관제 명령은 examples/control-pc.json 형식으로 작성하세요.")
    if plan["destination"] not in ("A", "B") or plan["first"] not in ("F1", "F2"):
        raise ValueError("출고 목적지는 A/B, 우선 입고 지게차는 F1/F2 중에서 선택하세요.")
    picks, loads = plan["picks"], plan["forklift_loads_kg"]
    if not isinstance(picks, dict) or set(picks) != set(ROBOTS):
        raise ValueError("R1과 R2에 각각 피킹 작업 하나를 배정하세요.")
    for job in picks.values():
        if (not isinstance(job, dict) or set(job) != {"sector", "sku"}
                or not isinstance(job["sector"], str) or job["sector"] not in SECTORS
                or not isinstance(job["sku"], str) or job["sku"] not in PRODUCTS):
            raise ValueError("선반 주소와 기본 품목 코드를 확인하세요.")
    if picks["R1"]["sector"] == picks["R2"]["sector"]:
        raise ValueError("같은 선반의 첫 칸을 두 번 배정할 수 없습니다.")
    if (not isinstance(loads, dict) or set(loads) != set(TRUCKS)
            or any(type(kg) not in (int, float) or not 0 < kg <= 100 for kg in loads.values())):
        raise ValueError("F1과 F2의 화물 질량은 각각 0 kg 초과 100 kg 이하로 입력하세요.")
    if "pallet_units" in plan:
        counts = plan["pallet_units"]
        if (not isinstance(counts, dict) or set(counts) != set(TRUCKS)
                or any(type(n) is not int or not 0 < n < 2**63 for n in counts.values())):
            raise ValueError("F1과 F2 팔레트의 예정 수량을 각각 양의 정수로 입력하세요.")
    settings(plan)
    return plan


def camera(cam, index, destination):
    focus, cam.distance, cam.azimuth, cam.elevation = VIEWS[index]
    if index == 2 and destination == "B":
        focus, cam.distance = (7.2, 0, .75), 19.
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = focus


class ControlPC:
    def __init__(self, model, data, plan, *, manual=False, db=None, reservation=None):
        self.model, self.data = model, data
        self.destination = plan["destination"]
        self.reservation = reservation
        self.picks = plan["picks"]
        self.loads = plan["forklift_loads_kg"]
        self.first = plan["first"]
        self.trucks = {n: Forklift(model, data, n) for n in TRUCKS}
        self.events = []
        self.incident = None
        self.traffic = None
        self.done = False
        self.paused = manual
        self.started = False
        self.keys = SimpleQueue()
        self.view = 0
        self.signals = {name: model.geom("pc_" + name).rgba for name in (*ROBOTS, *TRUCKS)}
        self.robot_states = dict.fromkeys(ROBOTS, "ready")
        # Index by contacting geom IDs. Allow only the intended wheel/ground,
        # runner/ground and matching tine/deck pairs at the inbound station.
        roots = model.body_rootid[model.geom_bodyid]
        self.forbidden = np.zeros((model.ngeom, model.ngeom), dtype=bool)
        for name, truck in self.trucks.items():
            for root in (model.body(name).id, truck.pallet.id):
                self.forbidden[roots == root, :] = roots != root
            self.forbidden[truck.runners, truck.floor] = False
            for g in np.flatnonzero(roots == model.body(name).id):
                if model.geom_type[g] == mujoco.mjtGeom.mjGEOM_CYLINDER:
                    self.forbidden[g, truck.floor] = False
            self.forbidden[truck.tines, truck.deck] = False
            self.forbidden[truck.deck, truck.tines] = False
        self.forbidden |= self.forbidden.T
        self.inbound = pallets.PalletRun(db if db is not None else pallets.connect(":memory:"),
                                         self.loads, plan.get("pallet_units"))
        self.next_refresh = 0.

    def contact(self, pairs):
        bad = self.forbidden[pairs[:, 0], pairs[:, 1]]
        if not bad.any():
            return False
        ids = pairs[np.argmax(bad)]
        self.incident = [self.model.geom(g).name or self.model.body(self.model.geom_bodyid[g]).name
                         or f"geom/{g}" for g in ids]
        return True

    def record(self, device, action, **extra):
        if device in self.trucks:
            self.inbound.transition(device, action, self.data.time)
            extra["pallet_id"] = self.inbound.by_truck[device]["pallet_id"]
        self.events.append({"t_s": round(self.data.time, 3), "device": device, "action": action, **extra})
        if device in self.signals:
            self.signals[device][:3] = ((.1, .88, .48) if action in ("done", "placed")
                                        else (1., .63, .1) if action == "wait_zone" else (.1, .71, .94))

    def pick_for(self, name, candidates):
        job = self.picks[name]
        return [u for u in candidates if u["sector"] == job["sector"] and u["sku"] == job["sku"]]

    def observe(self, event):
        name = event.get("robot")
        if name in self.robot_states:
            self.robot_states[name] = event["phase"]
            if event["phase"] == "withdraw":
                self.record(name, "placed", unit=event["unit"], qr=event["scanned_cart"])

    def command(self, traffic, dt):
        if not self.started:
            self.traffic = traffic
            if not traffic.claim(self.first, ZONE):
                return "inbound_zone_busy"
            self.started = True
            self.record("PC-01", "dispatch", destination=self.destination, first=self.first)
        for name, truck in self.trucks.items():
            phase = truck.phase
            error = truck.advance(traffic, dt)
            if error:
                self.record(name, error)
                return error
            if phase != truck.phase:
                self.record(name, truck.phase, cargo_kg=self.loads[name])
        self.done = all(t.phase == "done" for t in self.trucks.values())
        return None

    @property
    def owner(self):
        return self.traffic.owner.get(ZONE) if self.traffic else None

    def stop(self):
        for t in self.trucks.values():
            t.stop()

    def finish(self, reason):
        self.stop()
        self.inbound.finish(reason, self.trucks, self.data.time)

    def report(self):
        return {
            "station": "PC-01", "events": self.events, "zone_owner": self.owner,
            "run_id": self.inbound.run_id,
            "pallets": {r["pallet_id"]: r for r in pallets.rows(self.inbound.db, self.inbound.run_id)},
            "unexpected_contact": self.incident,
            "forklifts": {
                n: {"pallet_id": self.inbound.by_truck[n]["pallet_id"],
                    "phase": t.phase, "cargo_kg": self.loads[n], "tare_kg": TARE_KG,
                    "max_clearance_m": round(t.high, 4), "zone_wait_s": round(t.wait, 2),
                    "at_bay": t.unloaded and t.settled(),
                    "offset_mm": round(t.offset(BAY) * 1000, 2) if t.unloaded else None}
                for n, t in self.trucks.items()
            },
        }

    def panel(self):
        slot = (f" / {self.reservation['slot']}  {self.reservation['asset_id']}"
                if self.reservation else "")
        return "\n".join([
            (f"PC-01   OUT-{self.destination}{slot}   IN {self.owner or '-'}   {self.data.time:.1f} s"
             "     P pause   V view   X stop"),
            *(f"{n}   {self.trucks[n].phase}   {p['pallet_id']}   {p['status']}   "
              f"{p['remaining']}/{p['units']} pcs   IN {p['cargo_kg']:g} kg   {p['bay']}"
              for n, p in self.inbound.by_truck.items()),
        ])

    def labels(self, scene):
        """Use only the display scene so the picking cameras never see the overlay."""
        def label(point, text):
            if scene.ngeom >= scene.maxgeom:
                return
            geom = scene.geoms[scene.ngeom]
            mujoco.mjv_initGeom(geom, mujoco.mjtGeom.mjGEOM_LABEL, np.zeros(3), point,
                                np.eye(3).ravel(), np.ones(4))
            geom.label = text
            scene.ngeom += 1

        if self.view == 3:
            states = {**self.robot_states, **{n: t.phase for n, t in self.trucks.items()}}
            for i, (unit, state) in enumerate(states.items()):
                pid = self.inbound.by_truck[unit]["pallet_id"] + " " if unit in self.trucks else ""
                if pid:
                    state = self.inbound.by_truck[unit]["status"]
                label(self.data.body("PC-01").xpos + [-.65, .038, 1.66 - i * .15], f"{unit}  {pid}{state}")
        else:
            if self.view in (0, 2):
                for name in ROBOTS:
                    label(self.data.body(name + "_base").xpos + [0, 0, 1.55], name)
            if self.view in (0, 1):
                for name in self.trucks:
                    label(self.data.body(name).xpos + [-.65, 0, 2.42], f"{name}   {self.loads[name]:g} kg")
                    label(self.trucks[name].pallet.xpos + [-.35, 0, 1.12], self.inbound.by_truck[name]["pallet_id"])
                label(self.data.body("PC-01").xpos + [-.4, 0, 2.04], "PC-01")

    def refresh(self, viewer):
        if time.monotonic() >= self.next_refresh:
            self.inbound.refresh()
            for name, row in self.inbound.by_truck.items():
                if row["status"] == "hold":
                    self.signals[name][:3] = (1., .12, .08)
                elif self.trucks[name].phase == "done":
                    self.signals[name][:3] = (.1, .88, .48)
            self.next_refresh = time.monotonic() + .5
        with viewer.lock():
            viewer.user_scn.ngeom = 0
            self.labels(viewer.user_scn)

    def poll(self, viewer):
        while True:
            while not self.keys.empty():
                key = self.keys.get()
                if key == ord("X"):
                    self.record("PC-01", "stop")
                    return False
                if key == ord("V") and viewer:
                    self.view = (self.view + 1) % len(VIEWS)
                    with viewer.lock():
                        camera(viewer.cam, self.view, self.destination)
                if not self.started and key in (ord("1"), ord("2")):
                    self.first = "F" + chr(key)
                if key == 257 or (key == ord("P") and self.started):  # GLFW Enter or P
                    self.paused = key != 257 and not self.paused
                    if self.started:
                        self.record("PC-01", "pause" if self.paused else "resume")
            if not self.paused:
                return True
            if not viewer or not viewer.is_running():
                return False
            title = "PAUSED" if self.started else f"READY   1/2 select first: {self.first}"
            jobs = "\n".join(f"{k}   {v['sector']}   {v['sku']}" for k, v in self.picks.items())
            viewer.set_texts((mujoco.mjtFont.mjFONT_SHADOW, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                              f"{title}   Enter run\n{jobs}\n{self.panel()}", ""))
            self.refresh(viewer)
            viewer.sync()
            time.sleep(.03)


def pick(plan, timeout, viewer, on_frame, yard, reservation):
    stock = [dict(id=i, slot=1, **plan["picks"][n]) for i, n in enumerate(ROBOTS, 1)]
    order = Counter(unit["sku"] for unit in stock)
    station = "empty_bay" if reservation["inbound"] else "P-01"
    model = build_fleet(stock, order=order, cart_station=station, cart_destination=plan["destination"],
                        forklift_loads=plan["forklift_loads_kg"])
    data = mujoco.MjData(model)
    pc = ControlPC(model, data, plan, manual=viewer, db=yard.db, reservation=reservation)
    try:
        context = nullcontext()
        if viewer:
            from mujoco import viewer as gui
            context = gui.launch_passive(model, data, key_callback=pc.keys.put)
        with context as window:
            if window:
                with window.lock():
                    camera(window.cam, 0, pc.destination)
            report, receipts = run(model, data, stock, timeout, stock=stock, order=order, viewer=window,
                                   on_log=pc.observe, control_pc=pc, destination=pc.destination, on_frame=on_frame)
    finally:
        if not pc.inbound.finished:
            pc.finish("interrupted")
    if report["result"] == "passed":
        report["control_pc"]["out"] = yard.stage_cart(reservation["id"], report, receipts)
    return {**report, "receipts": receipts}


def stage_cart(yard, plan, timeout, viewer, on_frame, reservation):
    key = reservation["id"]
    started = False
    try:
        deployment = yard.deploy(key, viewer=viewer) if reservation["state"] == "reserved_folded" else None
        started = True
        report = pick(plan, timeout, viewer, on_frame, yard, reservation)
        if deployment:
            report["deployment"] = deployment
        return report
    finally:
        if yard.asset(key)["state"].startswith("reserved"):
            yard.release(key, hold=started)


def prepare(yard, plan, timeout, viewer, on_frame, config, *, with_cart):
    route = plan["destination"]
    report = {"result": "passed", "receipts": []}
    if with_cart:
        cart, pallet = yard.reserve_pair(route)
    else:
        pallet = yard.reserve(route, "pallet")
    try:
        if with_cart:
            report = stage_cart(yard, plan, timeout, viewer, on_frame, cart)
        if report["result"] == "passed":
            report["outbound_pallet"] = yard.stage_pallet(
                pallet["id"], route, config["outbound_pallet_units"], config["outbound_pallet_kg"])
        return report
    finally:
        if yard.asset(pallet["id"])["state"] == "reserved":
            yard.release(pallet["id"])


def execute(plan, timeout=420., *, viewer=False, on_frame=None, pallet_db=":memory:", dock=None):
    validate(plan)
    local = dock is None
    if local:
        dock = "stage-cart"
    if not 0 < timeout < float("inf") or dock not in MODES:
        raise ValueError("시간 제한과 도크 작업을 확인하세요.")
    route, config = plan["destination"], settings(plan)
    with closing(pallets.connect(pallet_db)) as db:
        yard = Yard(db)
        report = {"result": "passed", "receipts": []}
        trip = None
        try:
            if dock == "stage-cart":
                cart = yard.reserve(route, "cart", local=local)
                report = stage_cart(yard, plan, timeout, viewer, on_frame, cart)
            elif dock == "stage-pallet":
                report = prepare(yard, plan, timeout, viewer, on_frame, config, with_cart=False)
            elif dock in ("receive", "dispatch", "cycle"):
                if dock == "cycle":
                    if yard.queue(route):
                        raise Blocked(f"OUT-{route} 기존 물량을 먼저 출발시키세요.")
                    if not config["return_carts"] or not config["return_pallets"]:
                        raise ValueError("순환 운행에는 빈 팔레트와 롤테이너가 각각 필요합니다.")
                    order = Counter(j["sku"] for j in plan["picks"].values())
                    total = sum(TARE.values()) + config["outbound_pallet_kg"] + payload_kg(order)
                    if round(total, 6) > config["limit_kg"]:
                        raise Blocked("순환 운행 상차 중량 초과")
                with Trip(yard, route, config, viewer=viewer) as trip:
                    if dock != "dispatch":
                        trip.unload(leave=dock == "receive")
                    if dock == "cycle":
                        report = prepare(yard, plan, timeout, viewer, on_frame, config, with_cart=True)
                    if dock != "receive" and report["result"] == "passed":
                        trip.ship()
        except Blocked as exc:
            report.update(result="waiting", reason=str(exc))
        except InterruptedError as exc:
            report.update(result="cancelled", reason=str(exc))
        if trip:
            report["trip"] = trip.report
        if "outbound_pallet" in report:
            report["outbound_pallet"] = yard.asset(report["outbound_pallet"]["id"])
        if "out" in report.get("control_pc", {}):
            report["control_pc"]["out"] = yard.asset(report["control_pc"]["out"]["id"])
        return {**report, "mode": dock, "yard": yard.snapshot()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plan", type=Path, default=SAMPLE, help="PC-01 명령 JSON")
    parser.add_argument("--pallet-db", type=Path, default=pallets.DEFAULT_DB, help="입고 팔레트 SQLite 장부")
    parser.add_argument("--pallets", action="store_true", help="운행 없이 팔레트 관제 창 열기")
    parser.add_argument("--dock", choices=MODES, help="OUT 대기, 회수, 트럭 출발 또는 전체 순환")
    parser.add_argument("--viewer", action="store_true", help="관제 화면에서 Enter로 시작")
    parser.add_argument("--timeout", type=float, default=420., help="모의 시간 제한(초)")
    parser.add_argument("--output", type=Path, help="운행 결과와 장치별 이벤트를 JSON으로 저장")
    args = parser.parse_args()
    if args.pallets and (args.output or args.viewer or args.dock):
        parser.error("팔레트 관제 창은 운행 창과 별도 명령으로 열어 주세요.")
    if args.output and (args.output.resolve() in (args.plan.resolve(), SAMPLE.resolve())
                        or args.output.suffix.lower() != ".json"):
        parser.error("입력과 다른 .json 결과 파일을 지정하세요.")
    try:
        if args.pallets:
            from pallet_panel import show
            show(args.pallet_db)
            return 0
        report = execute(load_plan(args.plan), args.timeout, viewer=args.viewer, pallet_db=args.pallet_db,
                         dock=args.dock)
        text = json.dumps(report, ensure_ascii=False, allow_nan=False, indent=2)
        if args.output:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_text(text + "\n", encoding="utf-8")
        print(text)
        return int(report["result"] != "passed")
    except (OSError, ValueError, sqlite3.Error) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    raise SystemExit(main())
