"""같은 적재 과제를 기본 창고와 추가 장면에서 실행하고 JSON과 Markdown으로 비교한다."""

import argparse
import hashlib
import html
import json
import math
import statistics
from collections import Counter
from contextlib import suppress
from itertools import product
from pathlib import Path
from uuid import uuid4

import mujoco
from robot_probe import measure
from scene_assets import read_scene
from sector_stock import SECTORS

RUBRIC = {"start": 0, "lifted": 30, "at_cart": 60, "placed": 100}
INVALID = {"robot_contact", "fixture_contact", "simulation_error", "cancelled"}


def grade(row):
    """Only the probe's post-release receipt counts as completion."""
    if row["result"] in INVALID:
        return 0
    lift, cart = row["lifted_at_s"], row["at_cart_s"]
    if lift is None or not 0 < lift <= row["t_s"]:
        return RUBRIC["start"]
    if cart is None or not lift < cart <= row["t_s"]:
        return RUBRIC["lifted"]
    offset = row.get("offset_mm")
    if (row["result"] == "placed" and row["phase"] == "withdraw" and offset is not None
            and 0 <= offset < math.inf):
        return RUBRIC["placed"]
    return RUBRIC["at_cart"]


def exclusion(row):
    if row.get("fixture_contact", {}).get("initial"):
        return "initial_overlap"
    if row["result"] in ("cancelled", "simulation_error"):
        return row["result"]


def summarize(rows):
    scene, robot = rows[0]["scene"], rows[0]["robot"]
    excluded = Counter(reason for row in rows if (reason := exclusion(row)))
    rows = [row for row in rows if not exclusion(row)]
    completed = [row for row in rows if row["score"] == 100]
    return {
        "scene": scene, "robot": robot, "excluded": dict(excluded),
        "trials": len(rows), "placed": len(completed),
        "success_pct": round(100 * len(completed) / len(rows), 2) if rows else None,
        "mean_score": round(statistics.mean(r["score"] for r in rows), 2) if rows else None,
        "mean_placed_s": round(statistics.mean(r["t_s"] for r in completed), 2) if completed else None,
        "mean_offset_mm": round(statistics.mean(r["offset_mm"] for r in completed), 2) if completed else None,
        "failures": dict(Counter(r["result"] for r in rows if r["score"] != 100)),
    }


def benchmark(scenes, robots, sectors, masses, *, repeat, battery, timeout, avoid=False):
    rows, summary = [], []
    for name, scene in scenes.items():
        for robot in robots:
            group = []
            for sector, mass, trial in product(sectors, masses, range(1, repeat + 1)):
                row = measure(robot, sector, mass, battery=battery, timeout=timeout, scene=scene, avoid=avoid)
                reason = exclusion(row)
                row.update(scene=name, trial=trial, excluded=reason, score=None if reason else grade(row))
                group.append(row)
                print(name, robot, sector, mass, trial, row["result"], row["score"], flush=True)
            summary.append(summarize(group))
            rows.extend(group)
    return {
        "task": "PARTS slot 1 to P-01", "mujoco": mujoco.__version__, "timeout_s": timeout,
        "avoid_fixtures": avoid,
        "scene_sha256": {k: hashlib.sha256(json.dumps(v, sort_keys=True).encode()).hexdigest()
                         for k, v in scenes.items() if v is not None},
        "rubric": RUBRIC, "zero_on": ["robot_contact", "fixture_contact"], "summary": summary, "trials": rows,
    }


def markdown(report):
    def cell(value):
        if value is None:
            return "—"
        return html.escape(" ".join(str(value).splitlines())).replace("|", "\\|")

    lines = [
        "# 로봇별 상자 적재 시험", "",
        (f"MuJoCo {report['mujoco']} · PARTS 첫 칸 → P-01 · 제한 {report['timeout_s']}초 · "
         f"우회 {'사용' if report['avoid_fixtures'] else '미사용'}"),
        "",
        ("들기 30점, 카트 QR 확인 60점, 적재 확인 100점. 주행 중 접촉은 0점이다. "
         "시작 시 겹침, 취소, 실행 오류는 분모에서 제외한다. "
         "평균 시간과 오차는 성공 건만 포함한다. 모의 시간과 배터리 값을 사용한다."), "",
        "| 장면 | 로봇 | 성공 / 유효 | 제외 | 성공률(%) | 평균 점수 | 성공 시간(s) | 오차(mm) |",
        "|---|---|---:|---:|---:|---:|---:|---:|",
    ]
    for s in report["summary"]:
        lines.append(f"| {cell(s['scene'])} | {s['robot']} | {s['placed']} / {s['trials']} | "
                     f"{sum(s['excluded'].values())} | {cell(s['success_pct'])} | {cell(s['mean_score'])} | "
                     f"{cell(s['mean_placed_s'])} | "
                     f"{cell(s['mean_offset_mm'])} |")
    lines += [
        "", "## 개별 결과", "",
        ("| 장면 | 로봇 | 선반 | kg | 회차 | 점수 | 결과 | 마지막 단계 | 들기(s) | QR(s) | 종료(s) | "
         "오차(mm) | 소모(%p) | 접촉 물체 | 접촉 주체 | 제외 사유 | 부품 최소 간격(mm) |"),
        "|---|---|---|---:|---:|---:|---|---|---:|---:|---:|---:|---:|---|---|---|---:|",
    ]
    for r in report["trials"]:
        gaps = [v["min_gap_mm"] for v in r.get("part_clearance", {}).values() if v["min_gap_mm"] is not None]
        cells = [r["scene"], r["robot"], r["sector"], r["mass_kg"], r["trial"], r["score"],
                 r["result"], r["phase"], r["lifted_at_s"], r["at_cart_s"], r["t_s"],
                 r.get("offset_mm"), r["battery"]["used_pct"], r.get("fixture_contact", {}).get("object"),
                 r.get("fixture_contact", {}).get("root"), r.get("excluded"), round(min(gaps), 3) if gaps else None]
        lines.append("| " + " | ".join(map(cell, cells)) + " |")
    if any(row.get("transits") for row in report["trials"]):
        lines += ["", "## 대기 위치와 교차로 사이 주행", "",
                  "| 장면 | 로봇 | 선반 | kg | 회차 | 주행 높이(m) | 상부 여유(m) | 선택 | 직선 경로를 막은 물체 |",
                  "|---|---|---|---:|---:|---:|---:|---|---|"]
        labels = {"direct": "직진", "detour": "우회", "no_route": "경로 없음"}
        for row in report["trials"]:
            for move in row.get("transits", []):
                cells = [row["scene"], row["robot"], row["sector"], row["mass_kg"], row["trial"],
                         move["height_m"], move["headroom_m"], labels[move["decision"]],
                         ", ".join(move["blocked_by"]) or None]
                lines.append("| " + " | ".join(map(cell, cells)) + " |")
    return "\n".join(lines) + "\n"


def publish(folder, name, body):
    temporary = folder / f".{name}.{uuid4().hex}.tmp"
    try:
        temporary.write_text(body, encoding="utf-8")
        temporary.replace(folder / name)
    finally:
        with suppress(OSError):
            temporary.unlink(missing_ok=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", type=Path, action="append", default=[], help="기본 장면과 비교할 JSON. 여러 번 지정 가능")
    parser.add_argument("--robot", choices=("both", "R1", "R2"), default="both")
    parser.add_argument("--avoid-fixtures", action="store_true", help="대기 위치와 교차로 사이에서 우회")
    parser.add_argument("--sector", choices=SECTORS, nargs="+", default=["1-R-2-3"])
    parser.add_argument("--mass-kg", type=float, nargs="+", default=[.3])
    parser.add_argument("--battery", type=float, default=100)
    parser.add_argument("--timeout", type=float, default=270)
    parser.add_argument("--repeat", type=int, default=1)
    parser.add_argument("--output", type=Path, default=Path("real2sim-local/results"), help="결과 폴더")
    args = parser.parse_args()
    if args.repeat < 1 or any(not 0 < mass < math.inf for mass in args.mass_kg):
        parser.error("반복 횟수와 질량은 0보다 큰 유한한 값이어야 합니다.")
    scenes = {"baseline": None}
    robots = ("R1", "R2") if args.robot == "both" else (args.robot,)
    run_id = uuid4().hex

    def status(state):
        return json.dumps({"run_id": run_id, "status": state}) + "\n"
    try:
        if any(path.resolve() in {(args.output / name).resolve() for name in
                                  ("status.json", "benchmark.json", "benchmark.md")} for path in args.scene):
            parser.error("장면 경로가 출력 경로와 같습니다.")
        args.output.mkdir(parents=True, exist_ok=True)
        publish(args.output, "status.json", status("running"))
        for path in args.scene:
            if path.stem in scenes:
                raise ValueError("장면 이름이 중복됩니다.")
            scenes[path.stem] = read_scene(path)
        report = benchmark(scenes, robots, args.sector, args.mass_kg, repeat=args.repeat,
                           battery=args.battery, timeout=args.timeout, avoid=args.avoid_fixtures)
        report["run_id"] = run_id
        payload = json.dumps(report, ensure_ascii=False, allow_nan=False, indent=2)
        archive = args.output / "runs" / run_id
        archive.mkdir(parents=True)
        for folder in (archive, args.output):
            publish(folder, "benchmark.json", payload + "\n")
            publish(folder, "benchmark.md", markdown(report) + f"\n실행 ID `{run_id}`\n")
        publish(args.output, "status.json", status("complete"))
        print(args.output / "benchmark.md")
    except (OSError, ValueError, RuntimeError) as error:
        with suppress(OSError):
            publish(args.output, "status.json", status("failed"))
        parser.error(str(error))


if __name__ == "__main__":
    main()
