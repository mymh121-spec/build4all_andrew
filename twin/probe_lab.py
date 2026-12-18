"""Repeatable physical trials, independent of stock.db."""
import argparse
import json
import random
import sqlite3
from pathlib import Path
from html import escape

from fleet_cargo import PRODUCTS
from robot_probe import measure
from sector_stock import SECTORS
from vision_lab import Replay


def save(db, row):
    with db:
        db.execute("CREATE TABLE IF NOT EXISTS trials(id INTEGER PRIMARY KEY, payload TEXT NOT NULL)")
        db.execute("INSERT INTO trials(payload) VALUES(?)", (json.dumps(row, allow_nan=False),))


def history(db, output):
    rows = [json.loads(r[0]) for r in db.execute("SELECT payload FROM trials ORDER BY id DESC")]
    cells = []
    for robot in ("R1", "R2"):
        cells.append(f"<h2>{robot}</h2><section>")
        for address in sorted(SECTORS):
            samples = [r for r in rows if r["sector"] == address and r["robot"] == robot]
            ok = sum(r["result"] == "placed" for r in samples)
            status = "none" if not samples else "ok" if ok == len(samples) else "warn"
            cells.append(f'<span class="{status}">{address}<br>{ok}/{len(samples)}</span>')
        cells.append("</section>")
    fields = ("robot", "sector", "sku", "controller", "mass_kg", "friction", "com_mm", "start_pct",
              "result", "phase", "t_s", "offset_mm", "seed")
    table = ["<tr>" + "".join(f"<th>{key}</th>" for key in fields) + "</tr>"]
    for row in rows:
        table.append("<tr>" + "".join(f"<td>{escape(str(row.get(k,'—')))}</td>" for k in fields) + "</tr>")
    output.write_text("""<!doctype html><meta charset=utf-8><title>운반 실험</title><style>
body{font:14px system-ui;margin:3%;color:#21343a}section{display:grid;grid-template-columns:repeat(12,1fr);gap:3px}
span,td,th{background:#edf0ee;text-align:center;padding:6px}.ok{background:#9ae1bf}.warn{background:#ffce94}
table{margin-top:2rem}th{background:#12393f;color:white}</style>
<h1>선반별 모의 운반 이력</h1>성공 / 전체 · 회색은 미시험, 주황은 실패 포함 · 조건이 다른 시험을 합산하며 실물 정격을 뜻하지 않습니다.
""" + "".join(cells) + "<table>" + "".join(table) + "</table>", encoding="utf8")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("directory", type=Path)
    p.add_argument("--seed", type=int, default=42)
    p.add_argument("--count", type=int, default=5)
    p.add_argument("--compare", action="store_true", help="두 정렬 정체 사례를 같은 조건에서 비교")
    p.add_argument("--mixed", action="store_true", help="기본 화물 5종 순환")
    args = p.parse_args()
    args.directory.mkdir(parents=True, exist_ok=True)
    rng = random.Random(args.seed)
    db = sqlite3.connect(args.directory / "history.sqlite3")
    for i in range(2 if args.compare else args.count):
        if args.compare:
            params = dict(robot=f"R{i+1}", sector=("4-R-2-3", "1-R-2-3")[i], mass_kg=1.5)
        else:
            sku = list(PRODUCTS)[i % len(PRODUCTS)] if args.mixed else "PARTS"
            params = dict(robot=rng.choice(["R1", "R2"]), sector=rng.choice(sorted(SECTORS)), sku=sku,
                          mass_kg=round(PRODUCTS[sku].mass * rng.uniform(.90, 1.07), 4),
                          friction=round(rng.uniform(.8, 1.2), 3), com_mm=rng.randint(-8, 8),
                          battery=rng.choice([21, 55, 100]))
        for mode in (("baseline", "pid") if args.compare else ("pid",)):
            replay = Replay()
            row = dict(measure(**params, timeout=180, controller=mode, recorder=replay), seed=args.seed)
            save(db, row)
            if replay.frames:
                trial_id = db.execute("SELECT last_insert_rowid()").fetchone()[0]
                replay.write(args.directory / f"camera-{trial_id}-{args.seed}-{mode}-{i}.html")
            history(db, args.directory / "history.html")
            print(json.dumps(row), flush=True)
    db.close()


if __name__ == "__main__":
    main()
