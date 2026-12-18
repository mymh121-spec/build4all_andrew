"""재고 원장과 분리해 운반 실험을 반복하고 이력을 남긴다."""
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


def markers(db, params, controller, limit):
    """같은 로봇과 시험 조건에서 선반별 가장 최근 결과를 보여 준다."""
    db.execute("CREATE TABLE IF NOT EXISTS trials(id INTEGER PRIMARY KEY, payload TEXT NOT NULL)")
    query = dict(robot=params["robot"], sku=params.get("sku", "PARTS"), mass_kg=params["mass_kg"],
                 friction=params.get("friction", 1.), com_mm=params.get("com_mm", 0.),
                 start_pct=params.get("battery", 100.), controller=controller, slot=1, timeout=limit)
    matches = dict.fromkeys(SECTORS)
    for payload, in db.execute("SELECT payload FROM trials ORDER BY id"):
        row = json.loads(payload)
        if all(row.get(k) == v for k, v in query.items()):
            matches[row["sector"]] = row["result"] == "placed"
    return matches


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
    fields = ("robot", "sector", "slot", "sku", "controller", "mass_kg", "friction", "com_mm", "start_pct",
              "result", "phase", "timeout", "t_s", "offset_mm", "seed")
    titles = ("로봇", "선반", "칸", "품목", "제어", "질량(kg)", "마찰 배율", "무게중심(mm)", "시작 잔량(%)",
              "결과", "마지막 동작", "제한(초)", "경과(초)", "편차(mm)", "시드")
    table = ["<tr>" + "".join(f"<th>{key}</th>" for key in titles) + "</tr>"]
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
    p.add_argument("--timeout", type=float, help="시험별 모의 초 제한. 비교는 기본 180초, 충전 포함 시험은 300초")
    p.add_argument("--compare", action="store_true", help="두 정렬 정체 사례를 같은 조건에서 비교")
    p.add_argument("--mixed", action="store_true", help="기본 화물 5종 순환")
    p.add_argument("--viewer", action="store_true", help="같은 조건의 이전 운반 결과를 선반에 표시")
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
            limit = args.timeout if args.timeout is not None else (180 if args.compare else 300)
            previous = markers(db, params, mode, limit) if args.viewer else None
            row = dict(measure(**params, timeout=limit, controller=mode, recorder=replay,
                               viewer=args.viewer, previous=previous),
                       seed=args.seed, timeout=limit, slot=1)
            save(db, row)
            if replay.frames:
                trial_id = db.execute("SELECT last_insert_rowid()").fetchone()[0]
                replay.write(args.directory / f"camera-{trial_id}-{args.seed}-{mode}-{i}.html")
            history(db, args.directory / "history.html")
            print(json.dumps(row), flush=True)
            if row["result"] == "cancelled":
                db.close()
                return
    db.close()


if __name__ == "__main__":
    main()
