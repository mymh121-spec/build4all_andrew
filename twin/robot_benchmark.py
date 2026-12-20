"""같은 적재 과제를 기본 창고와 추가 장면에서 실행하고 JSON과 Markdown으로 비교한다."""

import argparse
import html
import json
import math
import statistics
from collections import Counter
from itertools import product
from pathlib import Path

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


def summarize(rows):
    completed = [row for row in rows if row["score"] == 100]
    return {
        "scene": rows[0]["scene"], "robot": rows[0]["robot"],
        "trials": len(rows), "placed": len(completed),
        "success_pct": round(100 * len(completed) / len(rows), 2),
        "mean_score": round(statistics.mean(r["score"] for r in rows), 2),
        "mean_placed_s": round(statistics.mean(r["t_s"] for r in completed), 2) if completed else None,
        "mean_offset_mm": round(statistics.mean(r["offset_mm"] for r in completed), 2) if completed else None,
        "failures": dict(Counter(r["result"] for r in rows if r["score"] != 100)),
    }


def benchmark(scenes, robots, sectors, masses, *, repeat, battery, timeout):
    rows, summary = [], []
    for name, scene in scenes.items():
        for robot in robots:
            group = []
            for sector, mass, trial in product(sectors, masses, range(1, repeat + 1)):
                row = measure(robot, sector, mass, battery=battery, timeout=timeout, scene=scene)
                row.update(scene=name, trial=trial, score=grade(row))
                group.append(row)
                print(name, robot, sector, mass, trial, row["result"], row["score"], flush=True)
            summary.append(summarize(group))
            rows.extend(group)
    return {
        "task": "PARTS slot 1 to P-01", "mujoco": mujoco.__version__, "timeout_s": timeout,
        "rubric": RUBRIC, "zero_on": sorted(INVALID), "summary": summary, "trials": rows,
    }


def markdown(report):
    def cell(value):
        if value is None:
            return "—"
        return html.escape(" ".join(str(value).splitlines())).replace("|", "\\|")

    lines = [
        "# 로봇별 상자 적재 시험", "",
        f"MuJoCo {report['mujoco']} · PARTS 첫 칸 → P-01 · 제한 {report['timeout_s']}초",
        "",
        ("들기 30점, 카트 QR 확인 60점, 적재 확인 100점. 로봇·고정물 접촉 및 실행 오류는 0점이다. "
         "평균 시간과 오차는 성공 건만 포함한다. 모의 시간과 배터리 값을 사용한다."), "",
        "| 장면 | 로봇 | 성공 / 시도 | 성공률(%) | 평균 점수 | 성공 시간(s) | 오차(mm) |",
        "|---|---|---:|---:|---:|---:|---:|",
    ]
    for s in report["summary"]:
        lines.append(f"| {cell(s['scene'])} | {s['robot']} | {s['placed']} / {s['trials']} | "
                     f"{s['success_pct']} | {s['mean_score']} | {cell(s['mean_placed_s'])} | "
                     f"{cell(s['mean_offset_mm'])} |")
    lines += [
        "", "## 개별 결과", "",
        ("| 장면 | 로봇 | 선반 | kg | 회차 | 점수 | 결과 | 마지막 단계 | 들기(s) | QR(s) | 종료(s) | "
         "오차(mm) | 소모(%p) | 접촉 물체 |"),
        "|---|---|---|---:|---:|---:|---|---|---:|---:|---:|---:|---:|---|",
    ]
    for r in report["trials"]:
        cells = [r["scene"], r["robot"], r["sector"], r["mass_kg"], r["trial"], r["score"],
                 r["result"], r["phase"], r["lifted_at_s"], r["at_cart_s"], r["t_s"],
                 r.get("offset_mm"), r["battery"]["used_pct"], r.get("fixture_contact", {}).get("object")]
        lines.append("| " + " | ".join(map(cell, cells)) + " |")
    return "\n".join(lines) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", type=Path, action="append", default=[], help="기본 장면과 비교할 JSON. 여러 번 지정 가능")
    parser.add_argument("--robot", choices=("both", "R1", "R2"), default="both")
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
    try:
        for path in args.scene:
            if path.stem in scenes or path.resolve() == (args.output / "benchmark.json").resolve():
                parser.error("장면 이름이 중복되거나 출력 파일과 같습니다.")
            scenes[path.stem] = read_scene(path)
        args.output.mkdir(parents=True, exist_ok=True)
        report = benchmark(scenes, robots, args.sector, args.mass_kg, repeat=args.repeat,
                           battery=args.battery, timeout=args.timeout)
        payload = json.dumps(report, ensure_ascii=False, allow_nan=False, indent=2)
        (args.output / "benchmark.json").write_text(payload + "\n", encoding="utf-8")
        (args.output / "benchmark.md").write_text(markdown(report), encoding="utf-8")
        print(args.output / "benchmark.md")
    except (OSError, ValueError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
