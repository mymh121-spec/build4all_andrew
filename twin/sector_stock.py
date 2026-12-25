"""섹터별 실물 단위 재고와 입고·이동·출고 이력을 한 SQLite 파일에 보관한다."""

import argparse
import json
import sqlite3
from collections import Counter
from contextlib import closing, contextmanager
from copy import deepcopy
from dataclasses import dataclass
from datetime import datetime, timezone
from functools import partial
from html import escape
from pathlib import Path
from uuid import uuid4

from fleet_cargo import PRODUCTS as CATALOG
from fleet_cargo import (
    cage_plan,
    cart_label,
    check_load_limit,
    packing_version,
    payload_kg,
    read_product,
    split_carts,
)
from pallet_order import DECK

LEVEL_HEIGHTS = (DECK, 1.10, 2.00)


@dataclass(frozen=True)
class Sector:
    line: int
    side: str
    bay: int
    level: int
    marker: int

    @property
    def rack(self):
        return self.line if self.side == "L" else self.line + 1

    @property
    def sign(self):
        # Looking west from the pallet, the right is positive world Y.
        return 1 if self.side == "R" else -1


SECTORS = {
    f"{line}-{side}-{bay}-{level}": Sector(
        line, side, bay, level, (level - 1) * 16 + (line - 1) * 2 + bay - 1 + (8 if side == "L" else 0)
    )
    for line in range(1, 5)
    for bay in range(1, 3)
    for side in ("L", "R")
    for level in range(1, len(LEVEL_HEIGHTS) + 1)
}
OLD_CODES = {f"{s.line}-{s.bay}-1": code for code, s in SECTORS.items() if s.side == "R" and s.level == 1}


def canonical(code):
    return OLD_CODES.get(code, code)


CAPACITY = 3
ISSUE_SCHEMA = """CREATE TABLE IF NOT EXISTS slot_issues(
 id INTEGER PRIMARY KEY, sector TEXT NOT NULL REFERENCES sectors(code), slot INTEGER NOT NULL CHECK(slot BETWEEN 1 AND 3),
 ship_date TEXT NOT NULL, robot TEXT NOT NULL, expected_sku TEXT NOT NULL, scanned_sku TEXT,
 t_s REAL NOT NULL, detected_at TEXT NOT NULL DEFAULT(strftime('%Y-%m-%dT%H:%M:%fZ','now')), resolved_at TEXT)"""
OPEN_ISSUE_INDEX = (
    "CREATE UNIQUE INDEX IF NOT EXISTS open_slot_issue ON slot_issues(sector,slot) WHERE resolved_at IS NULL"
)
DEFERRED_PICKS = """CREATE VIEW IF NOT EXISTS deferred_picks AS
 WITH picked AS (
   SELECT m.ship_date, m.cart_no, COALESCE(m.scanned_cart,'A') AS route, u.sku, COUNT(*) AS qty
   FROM movements m JOIN units u ON u.id=m.unit
   WHERE m.action='ship' GROUP BY m.ship_date,m.cart_no,COALESCE(m.scanned_cart,'A'),u.sku
 )
 SELECT d.rowid AS queue_seq, d.day AS ship_date, d.route AS destination, j.key AS sku, j.value AS requested,
        COALESCE(p.qty,0) AS picked, j.value-COALESCE(p.qty,0) AS missing, d.cart_no AS cart_no
 FROM dispatches d JOIN json_each(d.manifest) j
 LEFT JOIN picked p ON p.ship_date=d.day AND p.route=d.route AND p.cart_no=d.cart_no AND p.sku=j.key
 WHERE json_extract(d.result,'$.result') IN ('partial','needs_review') AND j.value>COALESCE(p.qty,0)"""
SCHEMA = """
CREATE TABLE IF NOT EXISTS sectors(code TEXT PRIMARY KEY, marker INTEGER NOT NULL UNIQUE);
CREATE TABLE IF NOT EXISTS units(
 id INTEGER PRIMARY KEY, sku TEXT NOT NULL, sector TEXT REFERENCES sectors(code),
 slot INTEGER CHECK(slot BETWEEN 1 AND 3), CHECK((sector IS NULL)=(slot IS NULL)), UNIQUE(sector,slot));
CREATE TABLE IF NOT EXISTS dispatches(day TEXT PRIMARY KEY, manifest TEXT NOT NULL, result TEXT NOT NULL);
CREATE TABLE IF NOT EXISTS movements(
 seq INTEGER PRIMARY KEY, at_utc TEXT NOT NULL DEFAULT(strftime('%Y-%m-%dT%H:%M:%fZ','now')),
 unit INTEGER NOT NULL REFERENCES units(id), action TEXT NOT NULL, origin TEXT, origin_slot INTEGER,
 destination TEXT, dest_slot INTEGER, ship_date TEXT, robot TEXT, scanned TEXT, scanned_sku TEXT);
"""


def connect(path, *, create=False):
    if not create and not Path(path).is_file():
        raise ValueError("먼저 init으로 재고 DB를 만드세요.")
    db = sqlite3.connect(path, timeout=5)
    db.row_factory = sqlite3.Row
    db.execute("PRAGMA foreign_keys=ON")
    try:
        if (
            db.execute("PRAGMA user_version").fetchone()[0] < 14
            and db.execute("SELECT 1 FROM sqlite_master WHERE type='table' AND name='sectors'").fetchone()
        ):
            with db:
                db.execute("BEGIN IMMEDIATE")
                if db.execute("PRAGMA user_version").fetchone()[0] == 0:
                    db.execute("PRAGMA defer_foreign_keys=ON")
                    for old, new in OLD_CODES.items():
                        db.execute("UPDATE sectors SET code=? WHERE code=?", (new, old))
                        db.execute("UPDATE units SET sector=? WHERE sector=?", (new, old))
                        for col in ("origin", "destination", "scanned"):
                            db.execute(f"UPDATE movements SET {col}=? WHERE {col}=?", (new, old))
                if db.execute("PRAGMA user_version").fetchone()[0] < 2:
                    register_sectors(db)
                upgrade_item_history(db)
    except sqlite3.Error:
        db.close()
        raise
    return db


def register_sectors(db):
    db.executemany("INSERT OR IGNORE INTO sectors VALUES(?,?)", [(k, s.marker) for k, s in SECTORS.items()])


def upgrade_item_history(db):
    if "scanned_sku" not in {r[1] for r in db.execute("PRAGMA table_info(movements)")}:
        db.execute("ALTER TABLE movements ADD COLUMN scanned_sku TEXT")
    old_issue = next((c for c in db.execute("PRAGMA table_info(slot_issues)") if c[1] == "scanned_sku"), None)
    if old_issue and old_issue[3]:
        db.execute("ALTER TABLE slot_issues RENAME TO old_slot_issues")
        db.execute(ISSUE_SCHEMA)
        db.execute("INSERT INTO slot_issues SELECT * FROM old_slot_issues")
        db.execute("DROP TABLE old_slot_issues")
    db.execute(ISSUE_SCHEMA)
    db.execute(OPEN_ISSUE_INDEX)
    if "scanned_cart" not in {r[1] for r in db.execute("PRAGMA table_info(movements)")}:
        db.execute("ALTER TABLE movements ADD COLUMN scanned_cart TEXT CHECK(scanned_cart IN ('A','B'))")
    if "route" not in {r[1] for r in db.execute("PRAGMA table_info(dispatches)")}:
        db.execute("DROP VIEW IF EXISTS deferred_picks")
        db.execute("ALTER TABLE dispatches RENAME TO old_dispatches")
        db.execute("""CREATE TABLE dispatches(day TEXT NOT NULL, manifest TEXT NOT NULL, result TEXT NOT NULL,
                   route TEXT NOT NULL DEFAULT 'A' CHECK(route IN ('A','B')), PRIMARY KEY(day,route))""")
        db.execute("""INSERT INTO dispatches(rowid,day,manifest,result)
                   SELECT rowid,day,manifest,result FROM old_dispatches""")
        db.execute("DROP TABLE old_dispatches")
    if "cart_no" not in {r[1] for r in db.execute("PRAGMA table_info(dispatches)")}:
        db.execute("DROP VIEW IF EXISTS deferred_picks")
        db.execute("ALTER TABLE dispatches RENAME TO single_dispatches")
        db.execute("""CREATE TABLE dispatches(day TEXT NOT NULL, manifest TEXT NOT NULL, result TEXT NOT NULL,
                   route TEXT NOT NULL DEFAULT 'A' CHECK(route IN ('A','B')), cart_no INTEGER NOT NULL DEFAULT 0,
                   PRIMARY KEY(day,route,cart_no))""")
        db.execute("""INSERT INTO dispatches(rowid,day,manifest,result,route)
                   SELECT rowid,day,manifest,result,route FROM single_dispatches""")
        db.execute("DROP TABLE single_dispatches")
        db.execute("ALTER TABLE movements ADD COLUMN cart_no INTEGER NOT NULL DEFAULT 0")
    if "scanned_cart_id" not in {r[1] for r in db.execute("PRAGMA table_info(movements)")}:
        db.execute("ALTER TABLE movements ADD COLUMN scanned_cart_id TEXT")
    db.execute(DEFERRED_PICKS)
    db.execute("""CREATE TABLE IF NOT EXISTS robot_batteries(
        robot TEXT PRIMARY KEY CHECK(robot IN ('R1','R2')),
        percent REAL NOT NULL CHECK(percent BETWEEN 0 AND 100))""")
    db.executemany("INSERT OR IGNORE INTO robot_batteries VALUES (?,100)", [("R1",), ("R2",)])
    db.execute("""CREATE TABLE IF NOT EXISTS load_refusals(
        id INTEGER PRIMARY KEY, at_utc TEXT NOT NULL DEFAULT(strftime('%Y-%m-%dT%H:%M:%fZ','now')),
        ship_date TEXT NOT NULL, destination TEXT NOT NULL, robot TEXT NOT NULL,
        unit INTEGER NOT NULL REFERENCES units(id), scanned_cart TEXT, reason TEXT NOT NULL, t_s REAL NOT NULL)""")
    db.execute("""CREATE TABLE IF NOT EXISTS sku_catalog(sku TEXT PRIMARY KEY, marker INTEGER UNIQUE NOT NULL,
               spec TEXT NOT NULL)""")
    if "expected_cart_id" not in {c[1] for c in db.execute("PRAGMA table_info(load_refusals)")}:
        db.execute("ALTER TABLE load_refusals ADD COLUMN expected_cart_id TEXT")
    db.execute("""CREATE TABLE IF NOT EXISTS dispatch_attempts(
        id INTEGER PRIMARY KEY, at_utc TEXT NOT NULL DEFAULT(strftime('%Y-%m-%dT%H:%M:%fZ','now')),
        day TEXT NOT NULL, route TEXT NOT NULL, cart_no INTEGER NOT NULL,
        manifest TEXT NOT NULL, report TEXT NOT NULL)""")
    db.execute("""CREATE TABLE IF NOT EXISTS dispatch_lease(
        dock INTEGER PRIMARY KEY CHECK(dock=1), token TEXT NOT NULL, unit_ids TEXT NOT NULL,
        expires INTEGER NOT NULL)""")
    db.execute("PRAGMA user_version=14")


def product_catalog(db):
    result = dict(CATALOG)
    for sku, spec in db.execute("SELECT sku,spec FROM sku_catalog ORDER BY marker"):
        result[sku] = read_product(json.loads(spec))
    return result


def register_product(db, spec):
    item = read_product(spec)
    sku = spec["sku"]
    if sku in CATALOG:
        raise ValueError("기존 품목의 코드는 재사용할 수 없습니다.")
    saved = db.execute("SELECT spec FROM sku_catalog WHERE sku=?", (sku,)).fetchone()
    if saved and read_product(json.loads(saved[0])) == item:
        return
    if saved or db.execute("SELECT 1 FROM sku_catalog WHERE marker=?", (item.marker,)).fetchone():
        raise ValueError("이미 사용 중인 SKU 또는 품목 마커입니다.")
    db.execute("INSERT INTO sku_catalog VALUES(?,?,?)", (sku, item.marker, json.dumps(spec)))


def battery_levels(db):
    return tuple(r[0] for r in db.execute("SELECT percent FROM robot_batteries ORDER BY robot"))


def setup(db, demo=False):
    db.executescript(SCHEMA)
    db.execute("BEGIN IMMEDIATE")
    register_sectors(db)
    upgrade_item_history(db)
    if demo:
        if db.execute("SELECT 1 FROM units LIMIT 1").fetchone():
            raise ValueError("입고 이력이 있는 DB에 예제 재고를 다시 넣을 수 없습니다.")
        for sector, sku, n in (
            ("1-R-1-1", "PARTS", 2),
            ("2-L-1-3", "PARTS", 1),
            ("1-R-2-2", "SUPPLIES", 2),
            ("2-L-2-1", "SUPPLIES", 1),
        ):
            put(db, sector, sku, n)


def free_slots(db, sector, n):
    if sector not in SECTORS or type(n) is not int or n < 1:
        raise ValueError("유효한 섹터와 양의 정수 수량을 지정하세요.")
    used = {r[0] for r in db.execute("SELECT slot FROM units WHERE sector=?", (sector,))}
    slots = [i for i in range(1, CAPACITY + 1) if i not in used]
    if len(slots) < n:
        raise ValueError(f"{sector}: 빈 자리는 {len(slots)}개입니다.")
    return slots[:n]


def put(db, sector, sku, n):
    sector = canonical(sector)
    if sku not in product_catalog(db):
        raise ValueError(f"알 수 없는 품목: {sku}")
    for slot in free_slots(db, sector, n):
        uid = db.execute("INSERT INTO units(sku,sector,slot) VALUES(?,?,?)", (sku, sector, slot)).lastrowid
        db.execute(
            "INSERT INTO movements(unit,action,destination,dest_slot) VALUES(?,'put',?,?)", (uid, sector, slot)
        )


def move(db, source, destination, sku, n):
    if not db.in_transaction:
        db.execute("BEGIN IMMEDIATE")
    source, destination = canonical(source), canonical(destination)
    if source == destination:
        raise ValueError("같은 섹터입니다.")
    slots = free_slots(db, destination, n)
    units = db.execute(
        """SELECT id,slot FROM units u WHERE sector=? AND sku=? AND NOT EXISTS(
             SELECT 1 FROM slot_issues i WHERE i.sector=u.sector AND i.slot=u.slot AND i.resolved_at IS NULL)
             AND u.id NOT IN (SELECT j.value FROM dispatch_lease l, json_each(l.unit_ids) j
                              WHERE l.expires > CAST(strftime('%s','now') AS INTEGER))
             ORDER BY slot LIMIT ?""",
        (source, sku, n),
    ).fetchall()
    if len(units) != n:
        raise ValueError("출발 섹터의 해당 재고가 부족합니다.")
    for u, slot in zip(units, slots):
        db.execute("UPDATE units SET sector=?,slot=? WHERE id=?", (destination, slot, u["id"]))
        db.execute(
            "INSERT INTO movements(unit,action,origin,origin_slot,destination,dest_slot) VALUES(?,'move',?,?,?,?)",
            (u["id"], source, u["slot"], destination, slot),
        )


def snapshot(db):
    stock = []
    for row in db.execute("""SELECT u.*,i.scanned_sku AS misplaced_sku, (i.id IS NOT NULL AND i.scanned_sku IS NULL) AS label_unreadable FROM units u
             LEFT JOIN slot_issues i ON i.sector=u.sector AND i.slot=u.slot AND i.resolved_at IS NULL
             WHERE u.sector IS NOT NULL ORDER BY u.sector,u.slot"""):
        unit = dict(row)
        if not unit["label_unreadable"]:
            del unit["label_unreadable"]
        if unit["misplaced_sku"] is None:
            del unit["misplaced_sku"]
        stock.append(unit)
    return stock


def choose_units(stock, order, *, allow_short=False):
    """같은 품목이면 서로 다른 라인을 우선해 두 작업자의 동시 피킹을 늘린다."""
    tasks = []
    for sku, qty in order.items():
        matching = [u for u in stock if u["sector"] and u["sku"] == sku]
        available = [u for u in matching if not (u.get("misplaced_sku") or u.get("label_unreadable"))]
        if len(matching) < qty and not allow_short:
            raise ValueError(f"{sku}: 주문 {qty}개, 가용 재고 {len(available)}개")
        for _ in range(min(qty, len(available))):
            previous = SECTORS[tasks[-1]["sector"]].line if tasks else None
            pick = next((u for u in available if SECTORS[u["sector"]].line != previous), available[0])
            available.remove(pick)
            tasks.append(pick)
    return tasks


def pallet_units(db, day, destination="A", cart_no=0):
    units = [
        dict(r)
        for r in db.execute(
            """SELECT u.id,u.sku,u.sector,u.slot,m.dest_slot AS pallet_slot
        FROM movements m JOIN units u ON u.id=m.unit WHERE m.ship_date=? AND m.action='ship'
        AND COALESCE(m.scanned_cart,'A')=? AND m.cart_no=? ORDER BY m.dest_slot""",
            (day, destination, cart_no),
        )
    ]
    if units:
        saved = db.execute("SELECT manifest,result FROM dispatches WHERE day=? AND route=? AND cart_no=?", (day, destination, cart_no)).fetchone()
        report = json.loads(saved["result"]) if saved else {}
        count = sum(json.loads(saved["manifest"]).values()) if saved else 4
        for unit in units:
            unit["cart_destination"] = destination
            unit["cart_no"] = cart_no
            unit["packing_version"] = report.get("packing_version", 0)
            unit["packing_count"] = count
            unit["packing_order"] = json.loads(saved["manifest"]) if saved else None
            unit["roll_pose"] = report.get("roll_poses", {}).get(str(unit["pallet_slot"]))
            unit["cylinder_quat"] = report.get("cylinder_quats", {}).get(str(unit["pallet_slot"]))
            unit["packed_pose"] = report.get("packed_poses", {}).get(str(unit["pallet_slot"]))
    return units


def resolve_issue(db, sector, slot):
    changed = db.execute(
        """UPDATE slot_issues SET resolved_at=strftime('%Y-%m-%dT%H:%M:%fZ','now')
            WHERE sector=? AND slot=? AND resolved_at IS NULL""",
        (sector, slot),
    )
    if not changed.rowcount:
        raise ValueError("이 칸에는 미해결 오배치가 없습니다.")


def record_misplacements(db, day, issues, available):
    catalog = product_catalog(db)
    slots = {(u["sector"], u["slot"]): u for u in available.values()}
    rejected = set()
    for issue in issues:
        unit = slots.get((issue["sector"], issue["slot"]))
        if (
            not unit
            or unit["id"] in rejected
            or unit["sku"] != issue["expected_sku"]
            or (issue["scanned_sku"] is not None and issue["scanned_sku"] not in catalog)
            or issue["scanned_sku"] == unit["sku"]
            or issue["robot"] not in ("R1", "R2")
        ):
            raise ValueError("오배치 판독과 출발 칸이 일치하지 않습니다.")
        rejected.add(unit["id"])
        db.execute(
            """INSERT INTO slot_issues(sector,slot,ship_date,robot,expected_sku,scanned_sku,t_s,detected_at)
            VALUES(?,?,?,?,?,?,?,?)""",
            (
                unit["sector"],
                unit["slot"],
                day,
                issue["robot"],
                unit["sku"],
                issue["scanned_sku"],
                issue["t_s"],
                issue["detected_at"],
            ),
        )
    return rejected


def verify_receipts(receipts, tasks, staged, available, rejected, complete, plan):
    planned = Counter(u["sku"] for u in tasks)
    loaded = Counter(r.get("scanned_sku") for r in receipts)
    ids = {r["unit"] for r in receipts}
    if (
        loaded - planned
        or (complete and loaded != planned)
        or len(ids) != len(receipts)
        or not ids <= available.keys()
        or ids & rejected
    ):
        raise ValueError("물리 적재 수량과 주문 또는 가용 재고가 일치하지 않습니다.")

    reserved = {u["id"] for u in tasks}
    substitutions = Counter(available[i]["sku"] for i in ids - reserved)
    refused = Counter(available[i]["sku"] for i in rejected)
    if substitutions + (planned - loaded) - refused:
        raise ValueError("대체 또는 미적재 수량을 뒷받침하는 오배치 판독이 없습니다.")
    existing = {u["pallet_slot"] for u in staged}
    new = {r["pallet_slot"] for r in receipts}
    if (
        len(new) != len(receipts)
        or new & existing
        or any(type(i) is not int or i < 1 or i > len(plan) for i in new)
        or any(plan[i - 1].below is not None and plan[i - 1].below + 1 not in new | existing for i in new)
    ):
        raise ValueError("팔레트 적재 위치가 중복되거나 아래층 지지가 없습니다.")
    for r in receipts:
        u = available[r["unit"]]
        required = plan[r["pallet_slot"] - 1].sku
        if required and required != u["sku"]:
            raise ValueError("화물 규격에 맞는 예약 칸이 아닙니다.")
        if r["tag"] != u["sector"] or r.get("scanned_sku") != u["sku"] or r["robot"] not in ("R1", "R2"):
            raise ValueError("물리 적재 결과와 출발 섹터 또는 품목 판독이 일치하지 않습니다.")
    return loaded


def dispatch_record(db, day, destination="A", cart_no=0):
    row = db.execute("SELECT result FROM dispatches WHERE day=? AND route=? AND cart_no=?", (day, destination, cart_no)).fetchone()
    return json.loads(row[0]) if row else {}


def cart_record(db, day, destination="A", cart_no=0):
    return dispatch_record(db, day, destination, cart_no).get("cart", {})


def parked_cart_snapshot(db, day, active_route):
    """같은 출고일에 다른 목적지로 적재한 카트의 마지막 위치와 화물을 복원한다."""
    row = db.execute("SELECT route,result,cart_no FROM dispatches WHERE day=? AND route<>? AND json_extract(result,'$.result') <> 'queued' ORDER BY rowid DESC LIMIT 1", (day, active_route)).fetchone()
    if not row:
        return None
    report = json.loads(row["result"])
    units = pallet_units(db, day, row["route"], row["cart_no"])
    station = report.get("cart", {}).get("station")
    if station is None:
        station = "outbound" if report["result"] == "passed" else "P-01" if units else "empty_bay"
    return {"station": station, "units": units, "cart_no": row["cart_no"]}


def dock_order(db, except_day=None, destination="A", cart_no=0):
    return db.execute(
        """SELECT day,manifest,cart_no FROM dispatches WHERE (day IS NOT ? OR cart_no<>?) AND route=? AND
           (json_extract(result,'$.cart.station')='P-01' OR
            (json_extract(result,'$.cart') IS NULL AND json_extract(result,'$.result')='partial'
             AND json_extract(result,'$.verified_packages')>0)) ORDER BY rowid LIMIT 1""",
        (except_day, cart_no, destination),
    ).fetchone()


@contextmanager
def _dispatch_reservation(db):
    """P-01 and the two robots are shared. Hold only the planned boxes during playback."""
    token = uuid4().hex
    acquired = False

    def run(simulate, stock, staged, tasks, key, previous):
        nonlocal acquired
        now = int(datetime.now(timezone.utc).timestamp())
        db.execute("DELETE FROM dispatch_lease WHERE expires<=?", (now,))
        if db.execute("SELECT 1 FROM dispatch_lease").fetchone():
            raise ValueError("P-01 출고 작업이 진행 중입니다. 완료 후 다시 시도하세요.")
        db.execute("INSERT INTO dispatch_lease VALUES(1,?,?,?)",
                   (token, json.dumps([u["id"] for u in tasks]), now + 3600))
        batteries = battery_levels(db)
        db.commit()
        acquired = True
        report, receipts = simulate(*deepcopy((stock + staged, tasks)))
        db.execute("BEGIN IMMEDIATE")
        owned = db.execute("DELETE FROM dispatch_lease WHERE token=? AND expires>?",
                           (token, int(datetime.now(timezone.utc).timestamp())))
        if not owned.rowcount:
            raise ValueError("출고 예약이 만료되었습니다. 재고를 확인한 뒤 다시 시도하세요.")
        current = db.execute("SELECT manifest,result FROM dispatches WHERE day=? AND route=? AND cart_no=?",
                             key).fetchone()
        if (current != previous or staged != pallet_units(db, *key) or batteries != battery_levels(db)
                or dock_order(db, *key)):
            raise ValueError("시뮬레이션 중 주문, 카트 또는 배터리 상태가 바뀌었습니다.")
        # Recheck substitutes and scanned positions too. Unrelated stock may have moved.
        touched = {u["id"] for u in tasks} | {r["unit"] for r in receipts}
        issues = {(i["sector"], i["slot"]) for i in report.get("misplacements", [])}
        latest = {u["id"]: u for u in snapshot(db)}
        for unit in stock:
            if unit["id"] in touched or (unit["sector"], unit["slot"]) in issues:
                if latest.get(unit["id"]) != unit:
                    raise ValueError("시뮬레이션 중 대상 재고가 바뀌었습니다. 다시 시도하세요.")
        return report, receipts

    try:
        yield run
    finally:
        # If validation or commit rolled back, the persisted lease still exists.
        if acquired and db.execute("SELECT 1 FROM dispatch_lease WHERE token=?", (token,)).fetchone():
            with db:
                db.execute("DELETE FROM dispatch_lease WHERE token=?", (token,))


def dispatch(db, day, order, simulate, *, park_only=False, destination="A", cart_no=0):
    """검증한 팔레트와 오배치 칸을 기록하고, 재실행 시 같은 팔레트의 미충족 수량만 배정한다."""
    with _dispatch_reservation(db) as reserved_simulation, db:
        if destination not in ("A", "B"):
            raise ValueError("주문 목적지는 A 또는 B여야 합니다.")
        db.execute("BEGIN IMMEDIATE")
        previous = db.execute("SELECT manifest,result FROM dispatches WHERE day=? AND route=? AND cart_no=?", (day, destination, cart_no)).fetchone()
        if previous:
            if json.loads(previous["manifest"]) != order:
                raise ValueError("이 날짜의 팔레트가 다른 수량으로 이미 출고되었습니다.")
            last = json.loads(previous["result"])
            last.setdefault("destination", destination)
            if last["result"] == "passed":
                return {**last, "result": "already_dispatched"}
        occupied = dock_order(db, day, destination, cart_no)
        if occupied:
            raise ValueError(f"P-01에 {occupied[0]} 주문의 롤테이너가 있습니다. 해당 주문을 먼저 마치세요.")
        stock = snapshot(db)
        staged = pallet_units(db, day, destination, cart_no)
        version = staged[0]["packing_version"] if staged else packing_version(order)
        catalog = product_catalog(db)
        plan = cage_plan(order, version, catalog)
        planned_kg = payload_kg(order, catalog)
        max_load_kg = last.get("max_load_kg") if previous else None
        if max_load_kg is not None and planned_kg > check_load_limit(max_load_kg):
            raise ValueError(f"저장된 주문 {planned_kg:g} kg이 카트 허용 하중 {max_load_kg:g} kg을 초과합니다.")
        needed = Counter(order) - Counter(u["sku"] for u in staged)
        tasks = [] if park_only else choose_units(stock, needed, allow_short=True)
        legacy_docked = previous and (
            last.get("cart", {}).get("station") == "P-01" or ("cart" not in last and staged)
        )
        if park_only and not legacy_docked:
            return last if previous else {"result": "already_parked"}
        if tasks or legacy_docked:
            report, receipts = reserved_simulation(simulate, stock, staged, tasks,
                                                   (day, destination, cart_no), previous)
        elif previous and last["result"] != "queued":
            return last
        else:
            report, receipts = {"result": "needs_review", "misplacements": []}, []
        report.update(planned_load_kg=planned_kg, max_load_kg=max_load_kg)

        def record_attempt(remaining):
            if tasks or legacy_docked:
                entry = dict(report, remaining_to_commit=dict(remaining))
                db.execute("""INSERT INTO dispatch_attempts(day, route, cart_no, manifest, report)
                              VALUES(?,?,?,?,?)""", (day, destination, cart_no, json.dumps(order),
                                                    json.dumps(entry, allow_nan=False)))

        available = {u["id"]: u for u in stock if not (u.get("misplaced_sku") or u.get("label_unreadable"))}
        rejected = record_misplacements(db, day, report.get("misplacements", []), available)
        if report["result"] not in ("passed", "partial", "needs_review"):
            record_attempt(needed)
            refusal = report.get("refused_load")
            if refusal:
                db.execute("""INSERT INTO load_refusals(ship_date,destination,robot,unit,scanned_cart,reason,t_s,expected_cart_id)
                           VALUES(?,?,?,?,?,?,?,?)""",
                           (day, destination, report["failed_robot"], refusal["unit"], refusal["scanned"],
                            report["result"], report["t_s"], cart_label(destination, cart_no)))
            return report
        if report.get("destination", destination) != destination or any(
            r.get("scanned_cart") != cart_label(destination, cart_no) for r in receipts
        ):
            raise ValueError("주문 목적지와 롤테이너 QR 판독이 일치하지 않습니다.")
        loaded = verify_receipts(receipts, tasks, staged, available, rejected, report["result"] == "passed", plan)
        for r in receipts:
            u = available[r["unit"]]
            db.execute("UPDATE units SET sector=NULL, slot=NULL WHERE id=?", (u["id"],))
            db.execute(
                """INSERT INTO movements(unit,action,origin,origin_slot,destination,dest_slot,ship_date,robot,scanned,scanned_sku,scanned_cart,cart_no,scanned_cart_id)
                          VALUES(?,'ship',?,?,'P-01',?,?,?,?,?,?,?,?)""",
                (
                    u["id"],
                    u["sector"],
                    u["slot"],
                    r["pallet_slot"],
                    day,
                    r["robot"],
                    r["tag"],
                    r["scanned_sku"],
                    destination,
                    cart_no,
                    r["scanned_cart"],
                ),
            )
        outstanding = needed - loaded
        total = len(staged) + len(receipts)
        if "cart" in report:
            cart = report["cart"]
            station = "holding" if outstanding else "outbound"
            if cart["coupled"] or not cart.get("braked") or not cart.get("doors_locked") or cart["station"] != station:
                raise ValueError("롤테이너의 위치, 제동 또는 앞문 잠금 상태를 확인하세요.")
            if any(not move.get("doors_locked") for move in cart["moves"]):
                raise ValueError("앞문 잠금이 확인되지 않은 롤테이너 이송입니다.")
            if not any(
                move["from"] == "P-01" and move["to"] == station and move["packages"] == total
                for move in cart["moves"]
            ):
                raise ValueError("적재 수량과 일치하는 롤테이너 이송 기록이 없습니다.")
            previous_moves = last.get("cart", {}).get("moves", []) if previous else []
            if previous and last.get("cart", {}).get("station") == "holding" and not any(
                move["from"] == "holding" and move["to"] == "P-01" and move["packages"] == len(staged)
                for move in cart["moves"]
            ):
                raise ValueError("보관한 롤테이너의 복귀 기록이 없습니다.")
            if previous_moves and any(move["from"] == "empty_bay" for move in cart["moves"]):
                raise ValueError("P-01에서 대기 중인 주문에 빈 롤테이너가 중복 반입됐습니다.")
            cart["moves"] = [*previous_moves, *cart["moves"]]
        report.update(
            destination=destination, cart_id=cart_label(destination, cart_no),
            packing_version=version,
            result=("partial" if total else "needs_review") if outstanding else "passed",
            verified_packages=total,
            outstanding=dict(outstanding),
        )
        if previous and last.get("jaw_contacts_n"):
            report["jaw_contacts_n"] = {**last["jaw_contacts_n"], **report.get("jaw_contacts_n", {})}
        record_attempt(outstanding)
        db.execute(
            """INSERT INTO dispatches(day,manifest,result,route,cart_no) VALUES(?,?,?,?,?) ON CONFLICT(day,route,cart_no)
                   DO UPDATE SET result=excluded.result""",
            (day, json.dumps(order), json.dumps(report), destination, cart_no),
        )
        if "batteries" in report:
            db.executemany("UPDATE robot_batteries SET percent=? WHERE robot=?",
                           [(report["batteries"][r]["percent"], r) for r in ("R1", "R2")])
        return report


def numbered_carts(db, route, parts):
    if len(parts) == 1:
        return {0: parts[0]}
    last = db.execute("SELECT COALESCE(MAX(cart_no),0) FROM dispatches WHERE route=?", (route,)).fetchone()[0]
    return dict(enumerate(parts, last + 1))


def run_orders(db, orders, simulate, on_result, *, include_deferred, by_destination=False,
               numbered=False, cart_limit=32, max_load_kg=None):
    """Persist every part before the first pick, then service new carts before backorders."""
    if max_load_kg is not None:
        check_load_limit(max_load_kg)
    if not by_destination:
        orders = {(day, "A"): order for day, order in orders.items()}
    with db:
        db.execute("BEGIN IMMEDIATE")
        stored = {(day, route, number): (json.loads(manifest), json.loads(result)["result"])
                  for day, route, number, manifest, result in db.execute(
                      "SELECT day,route,cart_no,manifest,result FROM dispatches ORDER BY rowid")
                  if by_destination or route == "A"}
        requests = {}
        catalog = product_catalog(db)
        for (day, route), order in orders.items():
            previous = {key: value[0] for key, value in stored.items() if key[:2] == (day, route)}
            if previous:
                total = Counter()
                for part in previous.values():
                    total.update(part)
                if total != order:
                    raise ValueError(f"{day} {route}행: 등록한 주문 수량과 일치하지 않습니다.")
                requests.update(previous)
                continue
            parts = split_carts(order, catalog, cart_limit, max_load_kg=max_load_kg)
            for number, part in numbered_carts(db, route, parts).items():
                requests[day, route, number] = part
                result = {"result": "queued", "planned_load_kg": payload_kg(part, catalog), "max_load_kg": max_load_kg}
                db.execute("""INSERT INTO dispatches(day,route,cart_no,manifest,result)
                           VALUES(?,?,?,?,?)""", (day, route, number, json.dumps(part), json.dumps(result)))
        # Never repartition an existing cart. Check the whole batch before the first pick.
        if max_load_kg is not None:
            for key, (part, state) in stored.items():
                if state == "passed" or (key not in requests and not include_deferred):
                    continue
                mass = payload_kg(part, catalog)
                if mass > max_load_kg:
                    label = cart_label(key[1], key[2])
                    raise ValueError(f"{key[0]} {label}의 기존 배정 {mass:g} kg이 허용 하중 {max_load_kg:g} kg을 초과합니다.")
                db.execute("""UPDATE dispatches SET result=json_set(result,'$.max_load_kg',?)
                              WHERE day=? AND route=? AND cart_no=?
                              AND coalesce(json_extract(result,'$.max_load_kg'),?) >= ?""",
                           (max_load_kg, *key, max_load_kg, max_load_kg))
    queue = sorted(key for key in requests if key not in stored)
    queue.extend(key for key, (_, state) in stored.items()
                 if state == "queued" and (key in requests or include_deferred))
    queue.extend(key for key, (_, state) in stored.items() if state != "queued" and
                 (key in requests or (include_deferred and state in ("partial", "needs_review"))))

    def execute(day, route, number, order, park_only=False):
        if numbered:
            callback = partial(simulate, day, route, number, order)
        elif by_destination:
            callback = partial(simulate, day, route, order)
        else:
            callback = partial(simulate, day, order)
        return dispatch(db, day, order, callback, park_only=park_only, destination=route, cart_no=number)

    completed = True
    for key in queue:
        day, route, number = key
        parked = None if stored.get(key, (None, None))[1] == "passed" else dock_order(db, day, route, number)
        if parked:
            old_day, manifest, old_number = parked
            on_result(old_day, execute(old_day, route, old_number, json.loads(manifest), True))
            if dock_order(db, day, route, number):
                return False
        order = requests[key] if key in requests else stored[key][0]
        report = execute(day, route, number, order)
        on_result(day, report)
        if report["result"] not in ("passed", "already_dispatched"):
            completed = False
            if report["result"] not in ("partial", "needs_review"):
                break
    return completed


def load_text(result):
    mass, limit = result.get("pallet_load_kg"), result.get("max_load_kg")
    text = "측정 전" if mass is None else f"{mass:.6f} kg"
    if limit is not None:
        text += f" / {limit:.6f} kg"
        if result.get("load_limit_exceeded"):
            text += " (한도 초과)"
        elif mass is not None and mass > limit:
            text += " (계산 허용 오차 이내)"
    return text


def write_report(db, path):
    """입고 당시 위치와 현재 칸을 한 시점의 읽기 트랜잭션에서 내보낸다."""
    if path.suffix.lower() != ".html":
        raise ValueError("보고서 출력 파일의 확장자는 .html이어야 합니다.")
    stock = snapshot(db)
    events = list(db.execute("SELECT m.*,u.sku FROM movements m JOIN units u ON u.id=m.unit ORDER BY seq DESC"))
    issues = list(db.execute("SELECT * FROM slot_issues ORDER BY id DESC"))
    deferred = db.execute("SELECT * FROM deferred_picks ORDER BY queue_seq,sku").fetchall()
    waiting_orders = {(r["ship_date"], r["destination"], r["cart_no"]) for r in deferred}
    blocks = []
    for code, sector in SECTORS.items():
        units = {u["slot"]: u for u in stock if u["sector"] == code}
        slots = []
        for n in range(1, CAPACITY + 1):
            u = units.get(n)
            desc = f"{escape(u['sku'])} <small>#{u['id']}</small>" if u else "비어 있음"
            if u and u.get("label_unreadable"):
                desc += " · <strong>품목 확인 필요</strong>"
            if u and u.get("misplaced_sku"):
                desc += f" · <strong>오배치</strong> (판독 {escape(u['misplaced_sku'])})"
            slots.append(f"<li><small>{n}번 칸</small> {desc}</li>")
        lines = []
        for e in events:
            if code not in (e["origin"], e["destination"]):
                continue
            action = {"put": "입고", "move": "이동", "ship": "출고"}[e["action"]]
            if e["action"] == "ship" and (e["ship_date"], e["scanned_cart"] or "A", e["cart_no"]) in waiting_orders:
                action = "카트 적재 · 출고 대기"
            origin = f"{e['origin']} / {e['origin_slot']}" if e["origin"] else "입고장"
            dest = f"{e['destination']} / {e['dest_slot']}"
            checked = f" · {e['ship_date']} {e['robot']} 판독 {e['scanned']}" if e["scanned"] else ""
            if e["action"] == "ship":
                checked += f" · 상자 라벨 {e['scanned_sku']}" if e["scanned_sku"] else " · 품목 판독 기록 없음"
                checked += f" · 카트 QR {e['scanned_cart_id'] or e['scanned_cart']}행" if e["scanned_cart"] else " · 카트 QR 기록 없음"
            lines.append(
                f"<p><b>{action} · {escape(e['sku'])} #{e['unit']}</b><br>{escape(origin)} → {escape(dest)}"
                f"{escape(checked)}<br><small>{escape(e['at_utc'])}</small></p>"
            )
        audits = []
        for issue in issues:
            if issue["sector"] == code:
                state = f"해제 {issue['resolved_at']}" if issue["resolved_at"] else "피킹 보류"
                audits.append(
                    f"<p>{issue['slot']}번 칸 · {escape(state)}<br>"
                    f"주문 {escape(issue['expected_sku'])} · 판독 {escape(issue['scanned_sku'] or '판독 불가 · 확인 필요')}<br>"
                    f"<small>{escape(issue['robot'])} · 출고일 {escape(issue['ship_date'])} · "
                    f"발견 {escape(issue['detected_at'])}</small></p>"
                )
        audit_html = (
            f"<details><summary>오배치 이력 {len(audits)}건</summary>{''.join(audits)}</details>"
            if audits
            else ""
        )
        blocks.append(
            f'<section id="{code}"><h2>{code}</h2><p>랙 {sector.rack} · {sector.line}번 통로 '
            f"{'왼쪽' if sector.side == 'L' else '오른쪽'} · {sector.level}단 · 선반 {LEVEL_HEIGHTS[sector.level - 1]:.2f} m</p>"
            f"<ul>{''.join(slots)}</ul><details><summary>변동 이력 {len(lines)}건"
            f"</summary>{''.join(lines)}</details>{audit_html}</section>"
        )
    stamp = datetime.now(timezone.utc).strftime("%Y-%m-%d %H:%M UTC")
    faces = []
    for line in range(1, 5):
        left, right = f"{line}-L-1-1", f"{line}-R-1-1"
        faces.append(
            f'<tr><th>{line}번 통로</th><td><a href="#{left}">랙 {SECTORS[left].rack}</a></td>'
            f'<td><a href="#{right}">랙 {SECTORS[right].rack}</a></td></tr>'
        )
    cart_rows = []
    station_names = {"empty_bay": "빈 카트 대기장", "P-01": "적재장 P-01", "holding": "주문별 보관 인계장", "outbound": "출고장"}
    for day, route, number, payload in db.execute("SELECT day,route,cart_no,result FROM dispatches ORDER BY day,route,cart_no"):
        result = json.loads(payload)
        cart = result.get("cart")
        if cart:
            moves = " · ".join(
                f"{station_names[m['from']]} → {station_names[m['to']]} ({m['packages']}개)"
                for m in cart["moves"]
            )
            doors = "양쪽 잠김" if cart.get("doors_locked") else "기록 없음" if "doors_locked" not in cart else "미잠금"
            load = load_text(result)
            cart_rows.append(
                f"<tr><th>{escape(day)} · {cart_label(route, number)}행</th><td>{station_names[cart['station']]}</td>"
                f"<td>{load}</td><td>{doors}</td><td>{moves}</td></tr>"
            )
    cart_table = (
        (
            "<h2>롤테이너 이송</h2><table><tr><th>출고일</th><th>현재 위치</th><th>적재량 / 한도</th><th>앞문</th><th>이력</th></tr>"
            + "".join(cart_rows)
            + "</table>"
        )
        if cart_rows
        else ""
    )
    shortages = "".join(
        f"<tr><td>{escape(r['ship_date'])} · {cart_label(r['destination'], r['cart_no'])}행</td><td>{escape(r['sku'])}</td><td>{r['requested']}</td>"
        f"<td>{r['picked']}</td><td>{r['missing']}</td></tr>"
        for r in deferred
    )
    deferred_table = (
        (
            "<h2>후순위 피킹</h2><table><tr><th>출고일</th><th>품목</th><th>주문</th><th>적재</th><th>미피킹</th></tr>"
            + shortages
            + "</table>"
        )
        if shortages
        else ""
    )
    attempts = []
    for seq, day, route, number, payload in db.execute(
            "SELECT id,day,route,cart_no,report FROM dispatch_attempts ORDER BY id DESC"):
        obs = json.loads(payload)
        remaining = sum(obs["remaining_to_commit"].values()) if "remaining_to_commit" in obs else "—"
        attempts.append(f"<tr><td>{seq}</td><td>{escape(day)} · {cart_label(route, number)}</td>"
                        f"<td>{escape(obs['result'])}</td><td>{obs.get('verified_packages', 0)}</td><td>{remaining}</td>"
                        f"<td>{obs['planned_load_kg']:.3f} kg</td><td>{load_text(obs)}</td></tr>")
    attempt_table = ("<h2>운행 시도 이력</h2><table><tr><th>순번</th><th>주문</th><th>종료 사유</th>"
                     "<th>적재 확인</th><th>미확정 수량</th><th>계획량</th><th>측정량 / 한도</th></tr>"
                     + "".join(attempts) + "</table>") if attempts else ""
    html = f"""<!doctype html><html lang="ko"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
    <title>섹터 재고와 입출고 이력</title><style>*{{box-sizing:border-box}}body{{background:#f4f4eb;color:#223b37;
    font:16px/1.6 system-ui,sans-serif;max-width:960px;margin:40px auto;padding:0 18px}}h1,h2,p{{margin:0 0 8px}}
    main{{display:grid;grid-template-columns:1fr 1fr;gap:14px}}section{{background:white;border:1px solid #bacdc2;
    border-radius:10px;padding:16px}}ul{{padding:0;list-style:none}}li,details p{{border-top:1px solid #d9e0d9;padding:5px 0}}
    small{{color:#556862}}summary,a{{color:#176550}}summary{{cursor:pointer;font-weight:bold}}
    table{{border-collapse:collapse;margin:12px 0 24px}}td,th{{text-align:left;padding:6px 20px 6px 0;border-bottom:1px solid #bacdc2}}
    @media(max-width:600px){{main{{grid-template-columns:1fr}}}}</style>
    <h1>섹터 재고와 입출고 이력</h1><p>{stamp} 기준 · 보관 중 {len(stock)}개 · 동쪽 팔레트에서 통로 안을 바라본 기준으로 라인-좌우-섹터-단을 표시합니다.</p>
    <table><thead><tr><th>통로</th><th>왼쪽 L</th><th>오른쪽 R</th></tr></thead><tbody>{"".join(faces)}</tbody></table>
    {deferred_table}{cart_table}{attempt_table}<main>{"".join(blocks)}</main></html>"""
    path.write_text(html, encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--db", type=Path, required=True)
    subs = parser.add_subparsers(dest="cmd", required=True)
    subs.add_parser("init").add_argument("--demo", action="store_true")
    for command in ("put", "move"):
        sub = subs.add_parser(command)
        sub.add_argument("sector", type=canonical, choices=SECTORS)
        if command == "move":
            sub.add_argument("destination", type=canonical, choices=SECTORS)
        sub.add_argument("sku")
        sub.add_argument("qty", type=int)
    subs.add_parser("register").add_argument("spec", type=Path)
    subs.add_parser("catalog")
    listing = subs.add_parser("list")
    listing.add_argument("--sector", type=canonical, choices=SECTORS)
    listing.add_argument("--sku")
    issues = subs.add_parser("issues", help="칸별 오배치 판독 이력 조회")
    issues.add_argument("--open", action="store_true", help="미해결 건만 보기")
    resolve = subs.add_parser("resolve", help="현장 정정 후 해당 칸의 피킹 보류 해제")
    resolve.add_argument("sector", type=canonical, choices=SECTORS)
    resolve.add_argument("slot", type=int, choices=range(1, CAPACITY + 1))
    subs.add_parser("report").add_argument("--output", required=True, type=Path)
    subs.add_parser("cart", help="날짜별 롤테이너 반입·반출 및 정차 위치 조회").add_argument("--day")
    subs.add_parser("deferred", help="후순위 주문별 주문·적재·미피킹 수량 조회")
    subs.add_parser("refusals", help="카트 적재가 거부된 개체, 목적지, QR 판독 및 사유 조회")
    subs.add_parser("attempts", help="출고 확정 전 중단된 운행을 포함한 시도별 상세 기록")
    sub = subs.add_parser("history")
    sub.add_argument("--sector", type=canonical, choices=SECTORS)
    args = parser.parse_args()
    try:
        with closing(connect(args.db, create=args.cmd == "init")) as db, db:
            if args.cmd == "init":
                setup(db, args.demo)
            elif args.cmd == "register":
                db.execute("BEGIN IMMEDIATE")
                spec = json.loads(args.spec.read_text(encoding="utf-8-sig"))
                register_product(db, spec)
                print(spec["sku"])
                return
            elif args.cmd == "catalog":
                for sku, item in product_catalog(db).items():
                    print(f"{sku}  mass_kg={item.mass:g}  top_load_kg={item.top_load:g}  "
                          f"length_m={item.length:g}  width_m={item.width:g}  height_m={item.height:g}  "
                          f"handling={item.handling}  marker={item.marker}  color={item.color}")
                return
            elif args.cmd in ("put", "move"):
                db.execute("BEGIN IMMEDIATE")
                if args.cmd == "put":
                    put(db, args.sector, args.sku, args.qty)
                else:
                    move(db, args.sector, args.destination, args.sku, args.qty)
            elif args.cmd == "resolve":
                resolve_issue(db, args.sector, args.slot)
                print(f"{args.sector} / {args.slot}번 칸 피킹 보류 해제")
                return
            else:
                db.execute("BEGIN")
            if args.cmd == "attempts":
                for row in db.execute("SELECT * FROM dispatch_attempts ORDER BY id"):
                    event = dict(row)
                    for key in ("manifest", "report"):
                        event[key] = json.loads(event[key])
                    print(json.dumps(event, ensure_ascii=False))
                return
            if args.cmd == "refusals":
                for row in db.execute("SELECT * FROM load_refusals ORDER BY id"):
                    event = dict(row)
                    event["expected_cart_id"] = event["expected_cart_id"] or "기록 없음"
                    print(json.dumps(event, ensure_ascii=False))
                return
            if args.cmd == "deferred":
                for row in db.execute("SELECT * FROM deferred_picks ORDER BY queue_seq,sku"):
                    print(json.dumps(dict(row), ensure_ascii=False))
                return
            if args.cmd == "cart":
                for day, route, number, payload in db.execute(
                    "SELECT day,route,cart_no,result FROM dispatches WHERE ? IS NULL OR day=? ORDER BY day,route,cart_no",
                    (args.day, args.day),
                ):
                    result = json.loads(payload)
                    cart = result.get("cart")
                    if cart:
                        loads = {k: result.get(k) for k in ("planned_load_kg", "expected_load_kg", "pallet_load_kg", "max_load_kg")}
                        print(json.dumps({"day": day, "destination": route, "cart_id": cart_label(route, number),
                                          **loads, **cart}, ensure_ascii=False))
                return
            if args.cmd == "issues":
                for row in db.execute(
                    "SELECT * FROM slot_issues WHERE NOT ? OR resolved_at IS NULL ORDER BY id", (args.open,)
                ):
                    print(json.dumps(dict(row), ensure_ascii=False))
                return
            if args.cmd == "report":
                if args.output.resolve() == args.db.resolve():
                    raise ValueError("재고 DB와 보고서는 다른 파일이어야 합니다.")
                write_report(db, args.output)
                print(args.output)
                return
            if args.cmd == "history":
                rows = db.execute(
                    """SELECT m.*,u.sku FROM movements m JOIN units u ON u.id=m.unit
                                   WHERE ? IS NULL OR origin=? OR destination=? ORDER BY seq""",
                    (args.sector,) * 3,
                )
                for row in rows:
                    event = dict(row)
                    for field in ("origin", "destination"):
                        address = SECTORS.get(event[field])
                        if address:
                            event[field + "_rack"] = address.rack
                    print(json.dumps(event, ensure_ascii=False))
            else:
                stock = snapshot(db)
                for sector, address in SECTORS.items():
                    if args.cmd == "list" and args.sector and args.sector != sector:
                        continue
                    matches = [u for u in stock if u["sector"] == sector]
                    if args.cmd == "list" and args.sku:
                        matches = [u for u in matches if u["sku"] == args.sku]
                        if not matches:
                            continue
                    contents = ", ".join(
                        f"{u['slot']}: {u['sku']} (#{u['id']})"
                        + (f" [오배치 · 판독 {u['misplaced_sku']}]" if u.get("misplaced_sku") else " [품목 확인 필요]" if u.get("label_unreadable") else "")
                        for u in matches
                    )
                    print(sector, f"[랙 {address.rack}]", contents or "빈 섹터")
    except (ValueError, sqlite3.Error, OSError) as exc:
        parser.exit(2, f"{exc}\n")


if __name__ == "__main__":
    main()
