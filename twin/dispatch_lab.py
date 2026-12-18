"""카메라 판독과 카트 이동, SQLite 원장으로 한국어 실습을 생성한다."""
import argparse
import base64
from contextlib import closing
import json
from pathlib import Path
import sqlite3

import mujoco
import cv2
import numpy as np
from fleet import run
from fleet_scene import build_fleet
from sector_stock import battery_levels, cart_record, dispatch, put, resolve_issue, setup

DAY = "2027-03-03"
ORDER = {"PARTS": 1, "SUPPLIES": 1}


def seed(db, inventory):
    db.row_factory = sqlite3.Row
    with db:
        setup(db)
        for lane, sku in inventory:
            put(db, f"{lane}-R-2-1", sku, 1)


def observe(db, *, swapped=False, blank=False, policy="queue"):
    events = []
    frames = []

    def capture(time, robot, lens, frame, detector, code):
        # 두 실습에서 예측을 마친 뒤에만 공개할 원본 카메라 기록이다.
        if blank or swapped:
            bgr = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
            ok, data = cv2.imencode(".webp", bgr, [cv2.IMWRITE_WEBP_QUALITY, 101])
            if not ok or not np.array_equal(bgr, cv2.imdecode(data, cv2.IMREAD_COLOR)):
                raise ValueError("판독 프레임 무손실 저장 실패")
            frames.append(dict(robot=robot, t_s=round(time, 3), lens=lens, code=code,
                               image=base64.b64encode(data).decode("ascii")))

    def simulate(stock, tasks):
        station = cart_record(db, DAY).get("station", "P-01")
        model = build_fleet(stock, order=ORDER, cart_station=station, swap_units=(1, 2) if swapped else None)
        if blank:
            model.geom_matid[model.geom("unit1_label").id] = -1
        return run(model, mujoco.MjData(model), tasks, 700, stock=stock, order=ORDER,
                   battery_percent=battery_levels(db), dispatch_policy=policy, on_log=events.append, on_read=capture)

    report = dispatch(db, DAY, ORDER, simulate)
    if report["result"] not in ("passed", "partial") or report["robot_contacts"]:
        raise RuntimeError(report)
    phases = {"withdraw", "item_unreadable", "item_mismatch"}
    fields = ("t_s", "robot", "sector", "tag", "unit", "sku", "scanned_sku", "scanned_cart", "phase")
    reads = [{k: e[k] for k in fields} for e in events if e["phase"] in phases]
    shipped = [dict(row) for row in db.execute("""SELECT unit,scanned_sku,scanned_cart_id,robot
               FROM movements WHERE action='ship' AND ship_date=? ORDER BY seq""", (DAY,))]
    if report["verified_packages"] != len(shipped) or len({r["unit"] for r in shipped}) != len(shipped):
        raise RuntimeError("Duplicate or missing shipment receipt")
    return dict(reads=reads, frames=frames, shipments=shipped, count=len(shipped), missing=report["outstanding"],
                cart=report["cart_id"], station=report["cart"]["station"], moves=report["cart"]["moves"],
                time=report["t_s"], waits=report["waiting_s"], contacts=report["robot_contacts"])


def trial(mode):
    with closing(sqlite3.connect(":memory:")) as db:
        seed(db, [(1, "PARTS"), (2, "ROLL_TRAY"), (3, "SUPPLIES")])
        result = observe(db, swapped=mode == "swapped", blank=mode == "blank")
        if result["count"] != (2 if mode == "normal" else 1):
            raise RuntimeError(f"Unexpected {mode} result: {result}")
        if mode in ("blank", "swapped"):
            rejection = "item_unreadable" if mode == "blank" else "item_mismatch"
            expected = {("R1", rejection), ("R2", "withdraw")}
            actual = {(row["robot"], row["phase"]) for row in result["reads"]}
            if actual != expected or result["missing"] != {"PARTS": 1} or result["station"] != "holding":
                raise RuntimeError(f"The held slot interrupted the peer or lost the shortage: {result}")
        if mode in ("swapped", "blank"):
            issue = db.execute("SELECT sector,slot,scanned_sku FROM slot_issues WHERE resolved_at IS NULL").fetchone()
            expected_sku = None if mode == "blank" else "ROLL_TRAY"
            if issue is None or issue["scanned_sku"] != expected_sku or result["station"] != "holding":
                raise RuntimeError("Recovery requires a held cart and a confirmed mismatch")
            # Clearing the hold only updates the ledger. observe() rebuilds the
            # corrected shelf, including the operator's replacement label.
            # The resumed scene uses the corrected shelf layout and the saved cart and battery states.
            with db:
                resolve_issue(db, issue["sector"], issue["slot"])
            resumed = observe(db)
            repeated = dispatch(db, DAY, ORDER, None)
            if (resumed["cart"] != result["cart"] or resumed["station"] != "outbound" or resumed["missing"]
                    or len(resumed["reads"]) != 1 or resumed["count"] != 2
                    or resumed["shipments"][:1] != result["shipments"]
                    or {r["scanned_sku"] for r in resumed["shipments"]} != set(ORDER)
                    or [leg["to"] for leg in resumed["moves"][len(result["moves"]):]] != ["P-01", "outbound"]
                    or repeated["result"] != "already_dispatched"
                    or db.execute("SELECT count(*) FROM movements WHERE action='ship'").fetchone()[0] != 2):
                raise RuntimeError("Recovery did not complete the original order exactly once")
            result["recovery"] = resumed
        return result


def comparison():
    outcomes = {}
    with closing(sqlite3.connect(":memory:")) as original:
        seed(original, [(4, "PARTS"), (1, "SUPPLIES")])
        for policy in ("queue", "nearest", "joint"):
            with closing(sqlite3.connect(":memory:")) as clone:
                original.backup(clone)
                clone.row_factory = sqlite3.Row
                evidence = observe(clone, policy=policy)
                if evidence["count"] != 2 or evidence["station"] != "outbound" or evidence["missing"]:
                    raise RuntimeError(f"{policy}: incomplete dispatch")
                outcomes[policy] = evidence
    return outcomes


def write_page(output, results):
    template = Path(__file__).with_name("dispatch_lab_template.html").read_text(encoding="utf8")
    payload = json.dumps(results, ensure_ascii=False, allow_nan=False).replace("<", "\\u003c")
    output.write_text(template.replace("{{evidence}}", payload), encoding="utf8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    results = {mode: trial(mode) for mode in ("normal", "blank", "swapped")}
    results["comparison"] = comparison()
    write_page(args.output, results)
