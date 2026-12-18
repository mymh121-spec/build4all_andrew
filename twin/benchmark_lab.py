"""동일한 주문으로 배차·경로를 비교하고 중단 복구 전후의 모든 상태를 대조한다."""
import json
import tempfile
from pathlib import Path

from traffic_lab import checkpoint, create, digest, restore, run


def benchmark(count=1000):
    runs = []
    with tempfile.TemporaryDirectory() as tmp:
        for robots in (5, 10, 20):
            s = create(robots, count, seed=2026)
            run(s, 111)
            file = Path(tmp) / "checkpoint.json"
            checkpoint(s, file)
            resumed = restore(file)
            result = run(s)
            run(resumed)
            if (result["result"] != "completed" or set(s["orders"]) != set(s["done"])
                    or digest(s) != digest(resumed)):
                raise RuntimeError(result)
            runs.append(dict(**result, digest=digest(s)))
    comparison = []
    for method, policy in (("astar", "queue"), ("astar", "nearest"), ("astar", "joint"), ("dijkstra", "joint")):
        s = create(5, 50, 2026, policy, method)
        result = run(s)
        if result["result"] != "completed":
            raise RuntimeError(result)
        comparison.append(dict(method=method, policy=policy, **result))
    return dict(seed=2026, runs=runs, comparison=comparison)


if __name__ == "__main__":
    print(json.dumps(benchmark(), ensure_ascii=False, indent=2))
