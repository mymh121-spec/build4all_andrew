"""PC-01 persistent OUT queues. Physical picking and truck departure are separate events."""
import json
import math

from forklifts import TARE_KG

ROUTES = ("A", "B")
BAYS = (1, 2)
CART_KG = 4 + 5 * .55 + .12 + 4 * .2  # deck, wire panels, eye and wheels in l_cart
TARE = {"cart": CART_KG, "pallet": TARE_KG}

SCHEMA = """
CREATE TABLE IF NOT EXISTS yard_trip(
    id INTEGER PRIMARY KEY, truck TEXT NOT NULL, route TEXT NOT NULL CHECK(route IN ('A','B')),
    state TEXT NOT NULL, limit_kg REAL NOT NULL, created_utc TEXT DEFAULT CURRENT_TIMESTAMP
);
CREATE UNIQUE INDEX IF NOT EXISTS single_dock ON yard_trip((1))
    WHERE state NOT IN ('departed','cancelled');
CREATE TABLE IF NOT EXISTS yard_asset(
    id INTEGER PRIMARY KEY, kind TEXT NOT NULL CHECK(kind IN ('cart','pallet')),
    state TEXT NOT NULL, route TEXT CHECK(route IN ('A','B')), slot INTEGER CHECK(slot IN (1,2)),
    inbound INTEGER REFERENCES yard_trip, outbound INTEGER REFERENCES yard_trip,
    run_id INTEGER REFERENCES pallet_runs, units INTEGER DEFAULT 0, cargo_kg REAL DEFAULT 0,
    manifest TEXT DEFAULT '{}', UNIQUE(route,slot)
);
CREATE TABLE IF NOT EXISTS yard_event(
    seq INTEGER PRIMARY KEY, asset INTEGER REFERENCES yard_asset, trip INTEGER REFERENCES yard_trip,
    action TEXT NOT NULL, route TEXT, slot INTEGER, recorded_utc TEXT DEFAULT CURRENT_TIMESTAMP
);
"""


class Blocked(ValueError):
    """This job needs another slot, empty or truck. No picking has started."""


def identify(row):
    prefix = "C" if row["kind"] == "cart" else "OP"
    return {**row, "asset_id": f"{prefix}-{row['id']:04d}",
            "gross_kg": round(TARE[row["kind"]] + row["cargo_kg"], 6),
            "manifest": json.loads(row["manifest"])}


def valid_kg(value):
    return type(value) in (int, float) and 0 < value < math.inf


class Yard:
    def __init__(self, db):
        self.db = db
        db.executescript(SCHEMA)

    def asset(self, key, *states):
        row = self.db.execute("SELECT * FROM yard_asset WHERE id=?", (key,)).fetchone()
        if not row or (states and row["state"] not in states):
            raise ValueError("운반구 ID 또는 현재 상태를 확인하세요.")
        return identify(row)

    def _event(self, action, key=None, trip=None):
        r = self.asset(key) if key else {}
        self.db.execute("INSERT INTO yard_event(asset,trip,action,route,slot) VALUES(?,?,?,?,?)",
                        (key, trip, action, r.get("route"), r.get("slot")))

    def _empty(self, kind, trip=None):
        state = "folded" if kind == "cart" and trip else "empty"
        key = self.db.execute("INSERT INTO yard_asset(kind,state,inbound) VALUES(?,?,?)",
                              (kind, state, trip)).lastrowid
        self._event(state, key, trip)
        return key

    def queue(self, route):
        return [identify(r) for r in self.db.execute(
            "SELECT * FROM yard_asset WHERE route=? AND slot IS NOT NULL ORDER BY slot", (route,))]

    def snapshot(self):
        empty = dict(self.db.execute("""SELECT kind,COUNT(*) FROM yard_asset
            WHERE state IN ('folded','empty') GROUP BY kind"""))
        queues = {f"OUT-{r}": self.queue(r) for r in ROUTES}
        last = self.db.execute("""SELECT * FROM yard_trip WHERE state='departed'
            ORDER BY id DESC LIMIT 1""").fetchone()
        last_load = [identify(r) for r in self.db.execute(
            "SELECT * FROM yard_asset WHERE outbound=? AND state='shipped' ORDER BY id", (last["id"],)
        )] if last else []
        return {"capacity_per_route": len(BAYS), "queues": queues,
                "free": {name: len(BAYS) - len(q) for name, q in queues.items()},
                "empty": {k: empty.get(k, 0) for k in TARE},
                "last_departure": {**last, "shipment": last_load} if last else None,
                "hold": [identify(r) for r in self.db.execute("SELECT * FROM yard_asset WHERE state='hold'")],
                "dock": [dict(t) for t in self.db.execute(
                    "SELECT * FROM yard_trip WHERE state NOT IN ('departed','cancelled')")]}

    def reserve(self, route, kind, *, local=False):
        if route not in ROUTES or kind not in TARE:
            raise ValueError("목적지 또는 운반구 유형을 확인하세요.")
        with self.db:
            self.db.execute("BEGIN IMMEDIATE")
            return self._reserve(route, kind, local)

    def reserve_pair(self, route):
        with self.db:
            self.db.execute("BEGIN IMMEDIATE")
            return self._reserve(route, "cart"), self._reserve(route, "pallet")

    def _reserve(self, route, kind, local=False):
        occupied = {row["slot"] for row in self.queue(route)}
        slot = next((n for n in BAYS if n not in occupied), None)
        if not slot:
            raise Blocked(f"OUT-{route} 포화")
        row = self.db.execute("""SELECT id FROM yard_asset a
            WHERE kind=? AND state IN ('folded','empty') AND NOT EXISTS (
                SELECT 1 FROM yard_asset b WHERE a.state='folded' AND b.inbound=a.inbound
                AND b.state='reserved_folded') ORDER BY id LIMIT 1""", (kind,)).fetchone()
        if row:
            key = row["id"]
        elif local and kind == "cart":
            # The original single-scene lesson starts with a local, open cart.
            key = self._empty(kind)
        else:
            raise Blocked("EMPTY-C 공급 필요" if kind == "cart" else "EMPTY-P 공급 필요")
        status = "reserved_folded" if self.asset(key)["state"] == "folded" else "reserved"
        self.db.execute("UPDATE yard_asset SET state=?,route=?,slot=? WHERE id=?",
                        (status, route, slot, key))
        self._event(status, key)
        return self.asset(key)

    def release(self, key, *, hold=False):
        with self.db:
            self.db.execute("BEGIN IMMEDIATE")
            row = self.asset(key, "reserved", "reserved_folded")
            state = "hold" if hold else ("folded" if row["state"] == "reserved_folded" else "empty")
            self._event(state, key)
            self.db.execute("UPDATE yard_asset SET state=?,slot=NULL,route=? WHERE id=?",
                            (state, row["route"] if hold else None, key))

    def deploy(self, key, *, viewer=False):
        from folding import operate
        row = self.asset(key, "reserved_folded")
        count = self.db.execute("""SELECT COUNT(*) FROM yard_asset WHERE inbound=? AND kind='cart'
            AND state IN ('folded','reserved_folded')""", (row["inbound"],)).fetchone()[0]
        motion = operate(count, deploy=True, units=row["units"], viewer=viewer)
        if not motion["deck_locked"]:
            raise ValueError("바닥판 전개 미확인")
        with self.db:
            self.db.execute("BEGIN IMMEDIATE")
            self.asset(key, "reserved_folded")
            self.db.execute("UPDATE yard_asset SET state='reserved' WHERE id=?", (key,))
            self._event("deployed", key, row["inbound"])
        return motion

    def _stage(self, key, route, kind, count, kg, manifest, run_id=None):
        with self.db:
            self.db.execute("BEGIN IMMEDIATE")
            row = self.asset(key, "reserved")
            if (row["kind"] != kind or row["route"] != route or not valid_kg(kg)
                    or type(count) is not int or not 0 < count < 2**63):
                raise ValueError("OUT 목적지, 운반구 종류, 수량 및 kg을 확인하세요.")
            self.db.execute("""UPDATE yard_asset SET state='staged', units=?, cargo_kg=?,
                manifest=?, run_id=? WHERE id=?""", (count, kg, json.dumps(manifest), run_id, key))
            self._event("staged", key)
            return self.asset(key)

    def stage_cart(self, key, report, receipts):
        cart = report["cart"]
        route = report["destination"]
        if (report["result"] != "passed" or cart["station"] != "outbound"
                or not cart["braked"] or not cart["doors_locked"] or cart["coupled"]
                or report["outstanding"] or report["load_limit_exceeded"]
                or not receipts or report["verified_packages"] != len(receipts)
                or len({r["unit"] for r in receipts}) != len(receipts)
                or any(r["scanned_cart"] != route for r in receipts)
                or not cart["moves"] or cart["moves"][-1]["packages"] != len(receipts)
                or cart["moves"][-1].get("from") != "P-01"
                or cart["moves"][-1].get("to") != "outbound"
                or not cart["moves"][-1].get("doors_locked")):
            raise ValueError("OUT 인계 검증 실패")
        goods = {r["unit"]: r["scanned_sku"] for r in receipts}
        return self._stage(key, route, "cart", len(goods), report["expected_load_kg"], goods,
                           report["control_pc"]["run_id"])

    def stage_pallet(self, key, route, count, kg):
        # The sealed outbound consignment is independent of inbound inspection stock.
        return self._stage(key, route, "pallet", count, kg, {"sealed_units": count})
