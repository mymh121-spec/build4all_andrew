"""PC-01 입고 팔레트 장부. 모의 운행과 작업자 확인을 별도 이벤트로 보관한다."""

import argparse
import json
import sqlite3
from contextlib import closing
from pathlib import Path

DEFAULT_DB = Path(__file__).resolve().parents[1] / "real2sim-local" / "pc-01" / "pallets.sqlite3"
STATUS = {
    "waiting": "입고 대기", "lifting": "인양 중", "queued": "진입 대기",
    "moving": "입고 운반 중", "lowering": "팔레트 하역 중", "inspection": "검수 대기",
    "hold": "검수 불일치 보류", "unloading": "상품 하역 중", "partial": "일부 하역 완료",
    "empty": "빈 팔레트 회수 대기", "collected": "회수 완료",
    "interrupted": "운행 중단", "review": "위치 확인 필요",
}
PHASES = {
    "ready": "waiting", "insert": "waiting", "lift": "lifting", "wait_zone": "queued",
    "carry": "moving", "lower": "lowering", "return": "inspection", "done": "inspection",
}
BAYS = {"F1": "IN-01", "F2": "IN-02"}

SCHEMA = """
CREATE TABLE IF NOT EXISTS pallet_runs(
    run_id INTEGER PRIMARY KEY AUTOINCREMENT, started_utc TEXT NOT NULL DEFAULT CURRENT_TIMESTAMP,
    result TEXT
);
CREATE TABLE IF NOT EXISTS inbound_pallets(
    pallet_id TEXT PRIMARY KEY, run_id INTEGER NOT NULL REFERENCES pallet_runs,
    truck TEXT NOT NULL, bay TEXT NOT NULL, cargo_kg REAL NOT NULL, units INTEGER NOT NULL CHECK(units>0),
    UNIQUE(run_id,truck)
);
CREATE TABLE IF NOT EXISTS pallet_events(
    seq INTEGER PRIMARY KEY, pallet_id TEXT NOT NULL REFERENCES inbound_pallets,
    recorded_utc TEXT NOT NULL DEFAULT CURRENT_TIMESTAMP, sim_s REAL,
    action TEXT NOT NULL, status TEXT NOT NULL, remaining INTEGER NOT NULL CHECK(remaining>=0),
    detail TEXT NOT NULL
);
CREATE INDEX IF NOT EXISTS pallet_history ON pallet_events(pallet_id,seq);
CREATE VIEW IF NOT EXISTS pallet_status AS
    SELECT p.*,r.result,e.seq,e.recorded_utc,e.sim_s,e.action,e.status,e.remaining,e.detail
    FROM inbound_pallets p JOIN pallet_runs r USING(run_id)
    JOIN pallet_events e ON e.seq=(SELECT MAX(seq) FROM pallet_events WHERE pallet_id=p.pallet_id);
"""


def connect(path=DEFAULT_DB):
    if str(path) != ":memory:":
        path = Path(path)
        if path.suffix.lower() not in (".sqlite3", ".db", ".sqlite"):
            raise ValueError("팔레트 장부에는 .sqlite3, .sqlite 또는 .db 경로를 지정하세요.")
        path.parent.mkdir(parents=True, exist_ok=True)
    db = sqlite3.connect(path, timeout=5)
    db.row_factory = sqlite3.Row
    try:
        db.execute("PRAGMA foreign_keys=ON")
        db.executescript(SCHEMA)
    except sqlite3.Error:
        db.close()
        raise
    return db


def describe(row):
    return {**row, "status_ko": STATUS[row["status"]]}


def rows(db, run_id=None):
    query = "SELECT * FROM pallet_status"
    args = ()
    if run_id is not None:
        query += " WHERE run_id=?"
        args = (run_id,)
    return [describe(r) for r in db.execute(query + " ORDER BY run_id DESC, truck", args)]


def history(db, pallet_id):
    events = db.execute("SELECT * FROM pallet_events WHERE pallet_id=? ORDER BY seq", (pallet_id,))
    result = [describe(r) for r in events]
    if not result:
        raise ValueError("등록되지 않은 팔레트입니다.")
    return result


def _append(db, pid, action, status, remaining, *, sim_s=None, detail=""):
    db.execute("""INSERT INTO pallet_events(pallet_id,action,status,remaining,sim_s,detail)
                  VALUES(?,?,?,?,?,?)""", (pid, action, status, remaining, sim_s, detail))


class PalletRun:
    """Commit only transitions. The viewer reads the local snapshot between steps."""

    def __init__(self, db, loads, units):
        self.db = db
        self.finished = False
        with db:
            self.run_id = db.execute("INSERT INTO pallet_runs DEFAULT VALUES").lastrowid
            for i, (truck, bay) in enumerate(BAYS.items(), 1):
                pid = f"P-{(self.run_id - 1) * len(BAYS) + i:03d}"
                count = units[truck] if units else 1
                db.execute("INSERT INTO inbound_pallets VALUES(?,?,?,?,?,?)",
                           (pid, self.run_id, truck, bay, loads[truck], count))
                _append(db, pid, "ready", "waiting", count, sim_s=0.)
        self.refresh()

    def refresh(self):
        self.by_truck = {r["truck"]: r for r in rows(self.db, self.run_id)}

    def transition(self, name, phase, t_s):
        row = self.by_truck[name]
        status = PHASES.get(phase, "review")
        with self.db:
            self.db.execute("BEGIN IMMEDIATE")
            remaining = self.db.execute("SELECT remaining FROM pallet_status WHERE pallet_id=?",
                                        (row["pallet_id"],)).fetchone()[0]
            _append(self.db, row["pallet_id"], phase, status, remaining, sim_s=round(t_s, 3))
        row.update(status=status, status_ko=STATUS[status], action=phase)

    def finish(self, result, trucks, t_s):
        if self.finished:
            return
        with self.db:
            self.db.execute("UPDATE pallet_runs SET result=? WHERE run_id=?", (result, self.run_id))
            for row in rows(self.db, self.run_id):
                truck = trucks[row["truck"]]
                if row["status"] == "review":
                    continue
                if truck.phase == "done" and truck.unloaded and truck.settled():
                    continue
                status = "review" if truck.unloaded or result == "forklift_contact" else "interrupted"
                _append(self.db, row["pallet_id"], result, status, row["remaining"], sim_s=round(t_s, 3))
        self.finished = True
        self.refresh()


def confirm(db, pid, action, *, label=None, count=None):
    """Accept absolute counts only. Serialize concurrent updates from PC windows."""
    with db:
        db.execute("BEGIN IMMEDIATE")
        row = db.execute("SELECT * FROM pallet_status WHERE pallet_id=?", (pid,)).fetchone()
        if row is None:
            raise ValueError("등록되지 않은 팔레트입니다.")
        if row["action"] == "return":
            raise ValueError("지게차가 복귀하면 검수할 수 있습니다.")
        status, remaining = row["status"], row["remaining"]
        detail = ""
        if action == "inspect" and status in ("inspection", "hold"):
            if not isinstance(label, str) or not label.strip() or type(count) is not int or count < 0:
                raise ValueError("판독한 팔레트 ID와 확인한 수량을 입력하세요.")
            detail = f"판독 {label.strip()} · 실수량 {count}개"
            status = "unloading" if label.strip() == pid and count == row["units"] else "hold"
        elif action == "unload" and status in ("unloading", "partial", "empty"):
            if type(count) is not int or not 0 <= count <= remaining:
                raise ValueError(f"남은 수량은 0~{remaining}개로 입력하세요.")
            if count == remaining:
                return describe(row)
            detail = f"{remaining - count}개 하역 확인"
            remaining, status = count, "partial" if count else "empty"
        elif action == "collect" and status == "empty":
            if label != pid:
                raise ValueError("회수할 빈 팔레트의 ID를 다시 확인하세요.")
            status = "collected"
        else:
            raise ValueError(f"‘{STATUS[status]}’ 상태에서는 해당 작업을 할 수 없습니다.")
        _append(db, pid, action, status, remaining, detail=detail)
        return describe(db.execute("SELECT * FROM pallet_status WHERE pallet_id=?", (pid,)).fetchone())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--db", type=Path, default=DEFAULT_DB)
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("list", help="전체 현황 조회").add_argument("--run", type=int)
    for action in ("history", "inspect", "unload", "collect"):
        cmd = commands.add_parser(action)
        cmd.add_argument("pallet_id")
        if action in ("inspect", "collect"):
            cmd.add_argument("--label", required=True, help="확인한 팔레트 ID")
        if action == "inspect":
            cmd.add_argument("--count", type=int, required=True, help="검수한 총수량")
        if action == "unload":
            cmd.add_argument("--remaining", dest="count", type=int, required=True, help="하역 후 남은 수량")
    args = parser.parse_args()
    try:
        with closing(connect(args.db)) as db:
            if args.command == "list":
                data = rows(db, args.run)
            elif args.command == "history":
                data = history(db, args.pallet_id)
            else:
                data = confirm(db, args.pallet_id, args.command, label=getattr(args, "label", None),
                               count=getattr(args, "count", None))
            print(json.dumps(data, ensure_ascii=False, indent=2))
    except (OSError, ValueError, sqlite3.Error) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
