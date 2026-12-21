"""One level dock shared by two route-specific delivery trucks."""
from dock_scene import transfer
from folding import BUNDLE, operate
from outbound import Blocked, TARE, valid_kg

TRUCKS = {"A": "TRUCK-01", "B": "TRUCK-02"}
DEFAULTS = {"return_carts": 5, "return_pallets": 2, "limit_kg": 500.,
            "outbound_pallet_kg": 40., "outbound_pallet_units": 8}


def settings(plan):
    values = plan.get("dock", {})
    if not isinstance(values, dict) or set(values) - set(DEFAULTS) - {"truck"}:
        raise ValueError("dock 설정을 확인하세요.")
    config = {"truck": TRUCKS[plan["destination"]], **DEFAULTS, **values}
    if config["truck"] != TRUCKS[plan["destination"]]:
        raise ValueError("트럭과 출고 목적지가 다릅니다.")
    for name in ("return_carts", "return_pallets"):
        if type(config[name]) is not int or not 0 <= config[name] <= BUNDLE:
            raise ValueError("반납 운반구는 종류별로 0~5대입니다.")
    units = config["outbound_pallet_units"]
    if (type(units) is not int or not 0 < units < 2**63
            or not valid_kg(config["outbound_pallet_kg"]) or not valid_kg(config["limit_kg"])):
        raise ValueError("출고 팔레트 수량과 화물 kg, 트럭 한도 kg은 양수로 지정하세요.")
    return config


class Trip:
    def __init__(self, yard, route, config, *, viewer=False):
        self.yard, self.db = yard, yard.db
        self.route, self.truck = route, config["truck"]
        if TRUCKS.get(route) != self.truck:
            raise ValueError("배차 목적지 불일치")
        self.limit = config["limit_kg"]
        self.returns = config["return_carts"], config["return_pallets"]
        self.viewer = viewer
        self.id = None
        self.report = {"truck": self.truck, "route": route, "limit_kg": self.limit}

    def _state(self, state):
        self.db.execute("UPDATE yard_trip SET state=? WHERE id=?", (state, self.id))
        self.yard._event(state, trip=self.id)
        self.report["state"] = state

    def __enter__(self):
        with self.db:
            self.db.execute("BEGIN IMMEDIATE")
            if self.yard.snapshot()["dock"]:
                raise Blocked("DOCK 사용 중")
            self.id = self.db.execute("""INSERT INTO yard_trip(truck,route,state,limit_kg)
                VALUES(?,?,'arrived',?)""", (self.truck, self.route, self.limit)).lastrowid
            self.report["trip_id"] = self.id
            self._state("arrived")
        return self

    def __exit__(self, *exc):
        if self.report["state"] == "departed":
            return
        # A cancelled guided move never commits a shipment. Keep completed unloads.
        with self.db:
            self.db.execute("BEGIN IMMEDIATE")
            for row in self.yard.queue(self.route):
                if row["outbound"] == self.id:
                    self.yard._event("restaged", row["id"], self.id)
            self.db.execute("""UPDATE yard_asset SET outbound=NULL,state='staged'
                WHERE outbound=? AND state='loading'""", (self.id,))
            self._state("cancelled")

    def unload(self, *, leave=False):
        carts, pallets = self.returns
        if self.report.get("state") != "arrived" or not carts + pallets:
            raise ValueError("하차할 빈 운반구와 입차 상태를 확인하세요.")
        kg = round(carts * TARE["cart"] + pallets * TARE["pallet"], 6)
        if kg > self.limit:
            raise Blocked("회수 중량 초과")
        # The last folded cage in each pack is the first one to be separated.
        folds = [operate(n, viewer=self.viewer and n == carts) for n in range(1, carts+1)]
        motion = transfer(self.route, returns=self.returns, depart=leave, viewer=self.viewer)
        with self.db:
            self.db.execute("BEGIN IMMEDIATE")
            ids = [self.yard._empty(kind, self.id) for kind, count in (("cart", carts), ("pallet", pallets))
                   for _ in range(count)]
            self._state("unloaded")
            if leave:
                self._state("departed")
        self.report.update(returns=[self.yard.asset(i)["asset_id"] for i in ids],
                           returned_kg=kg, folding=folds, unloading=motion)

    def ship(self):
        if self.report.get("state") not in ("arrived", "unloaded"):
            raise ValueError("도크에 도착한 트럭만 상차할 수 있습니다.")
        with self.db:
            self.db.execute("BEGIN IMMEDIATE")
            ready = [r for r in self.yard.queue(self.route) if r["state"] == "staged"]
            if not ready:
                raise Blocked(f"OUT-{self.route} 상차 가능 물량 없음")
            # Each physical lane has one slot on the truck. A heavy consignment
            # remains in OUT if the other lane can still ship on this trip.
            shipment, kg = [], 0.
            for row in ready:
                if row["route"] != self.route or not row["units"] or not row["manifest"]:
                    raise ValueError("출고 목적지 또는 명세 누락")
                if round(kg + row["gross_kg"], 6) <= self.limit:
                    shipment.append(row)
                    kg += row["gross_kg"]
                    self.db.execute("UPDATE yard_asset SET state='loading',outbound=? WHERE id=?",
                                    (self.id, row["id"]))
                    self.yard._event("loading", row["id"], self.id)
            if not shipment:
                raise Blocked("상차 중량 초과")
            approach = self.report["state"] == "arrived"
            self._state("loading")
        motion = transfer(self.route, shipment=shipment, approach=approach, viewer=self.viewer)
        if not motion["departed"] or motion["transferred"] != [r["asset_id"] for r in shipment]:
            raise ValueError("트럭 출발 또는 상차 명세 확인 실패")
        with self.db:
            self.db.execute("BEGIN IMMEDIATE")
            for row in shipment:
                key = row["id"]
                active = self.yard.asset(key, "loading")
                if active["outbound"] != self.id or active["slot"] != row["slot"]:
                    raise ValueError("상차 예약 변경")
                self.yard._event("loaded", key, self.id)
            self._state("loaded")
            for row in shipment:
                self.yard._event("shipped", row["id"], self.id)
                self.db.execute("UPDATE yard_asset SET state='shipped', slot=NULL WHERE id=?", (row["id"],))
            self._state("departed")
        self.report.update(loading=motion, shipped_kg=round(kg, 6),
                           shipment=[self.yard.asset(r["id"]) for r in shipment],
                           waiting=[r["asset_id"] for r in ready if r not in shipment])
