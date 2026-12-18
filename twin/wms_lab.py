"""로컬 가상 주문과 관제. 재고 DB와 분리된 단일 순차 실행 서버."""
import argparse
from http.server import BaseHTTPRequestHandler, HTTPServer
import json
from pathlib import Path

from traffic_lab import (DOCKS, HEIGHT, PACKABLE, PICKS, RACKS, WIDTH, add_order, checkpoint,
                         close_road, create, metrics, restore, run)


def telemetry(s):
    return dict(**metrics(s), fleet=[
        dict(id=f"R{r['home']}", cell=r["cell"], order=r["job"], charging=r["charging"],
             battery=r["energy"] / 10, alerts=r["alerts"], jobs=r["jobs"], wait_s=r["wait"],
             motor=r.get("current", 0)) for r in s["robots"]])


def serve(state, port, file=None):
    class Handler(BaseHTTPRequestHandler):
        def setup(self):
            super().setup()
            self.connection.settimeout(5)

        def reply(self, code, value, html=False):
            payload = value if html else json.dumps(value, ensure_ascii=False).encode()
            self.send_response(code)
            self.send_header("Content-Type", ("text/html" if html else "application/json") + "; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(payload)))
            self.end_headers()
            self.wfile.write(payload)

        def do_GET(self):
            if self.path == "/":
                return self.reply(200, Path(__file__).with_name("monitor.html").read_bytes(), True)
            if self.path == "/api/status":
                return self.reply(200, dict(**telemetry(state), width=WIDTH, height=HEIGHT, picks=PICKS,
                                            racks=sorted(RACKS), docks=DOCKS, closed=state["closed"],
                                            skus=PACKABLE))
            if self.path == "/api/orders":
                return self.reply(200, dict(orders=state["orders"], pending=state["pending"], done=state["done"]))
            self.reply(404, {"error": "경로를 확인하세요."})

        def do_POST(self):
            host = self.headers.get("Host")
            origin = self.headers.get("Origin")
            if (host not in {f"127.0.0.1:{self.server.server_port}", f"localhost:{self.server.server_port}"}
                    or origin not in (None, f"http://{host}")
                    or self.headers.get_content_type() != "application/json"):
                return self.reply(403, {"error": "로컬 JSON 요청만 허용됩니다."})
            try:
                length = int(self.headers.get("Content-Length", "0"))
                if not 0 < length <= 4096:
                    raise ValueError("요청 길이를 확인하세요.")
                data = json.loads(self.rfile.read(length))
                if not isinstance(data, dict):
                    raise ValueError("JSON 객체를 보내세요.")
                if self.path == "/api/orders":
                    created = add_order(state, data)
                    result = {"created": created, "id": data["id"]}
                elif self.path == "/api/pack":
                    from optimization import pack
                    grams = data.get("grams", 800)
                    if type(grams) is not int or not 1 <= grams <= 10000:
                        raise ValueError("카트 한도를 1~10000 g 사이로 입력하세요.")
                    batch = [state["orders"][key] for key in state["pending"][:8]]
                    if not batch:
                        raise ValueError("대기 주문이 없습니다.")
                    items = [(item["id"], item["sku"], item["dock"]) for item in batch]
                    return self.reply(200, pack(items, grams, seconds=2))
                elif self.path == "/api/step":
                    steps = data.get("steps", 1)
                    if type(steps) is not int or not 1 <= steps <= 100:
                        raise ValueError("진행 범위는 1~100초입니다.")
                    result = run(state, steps)
                elif self.path == "/api/close":
                    if any(type(data.get(key)) is not int for key in ("cell", "seconds")):
                        raise ValueError("통로 번호와 초를 지정하세요.")
                    result = {"closure": close_road(state, data["cell"], data["seconds"])}
                else:
                    return self.reply(404, {"error": "경로를 확인하세요."})
                if file:
                    checkpoint(state, file)
                self.reply(200, result)
            except (ValueError, UnicodeError) as error:
                self.reply(400, {"error": str(error)})

    return HTTPServer(("127.0.0.1", port), Handler)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--state", type=Path, default=Path("wms-checkpoint.json"))
    parser.add_argument("--robots", type=int, default=10)
    args = parser.parse_args()
    current = restore(args.state) if args.state.exists() else create(args.robots, 80)
    with serve(current, args.port, args.state) as server:
        print(f"관제 화면 http://127.0.0.1:{server.server_port}", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
