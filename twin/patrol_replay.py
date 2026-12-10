"""순회 로그와 평면도를 네트워크 없이 열 수 있는 HTML에 저장한다."""
import json
import tempfile
from pathlib import Path

from aisle_layout import AISLE_Y, LENGTH


TEMPLATE = Path(__file__).with_suffix(".html")


def write_replay(output, model, rows):
    racks = []
    for i in range(len(AISLE_Y) + 1):
        deck = model.geom(f"rack_top_{i}")
        x, y, z = model.body(f"rack_{i}").pos + deck.pos
        hx, hy, hz = deck.size
        racks.append(dict(x=x, y=y, hx=hx, hy=hy, height=z+hz))
    payload = dict(aisles=tuple(AISLE_Y), length=LENGTH, racks=racks, rows=rows)
    raw = json.dumps(payload, ensure_ascii=False, separators=(",", ":"), allow_nan=False).replace("<", "\\u003c")
    page = TEMPLATE.read_text(encoding="utf-8").replace("<!--PATROL_DATA-->", raw, 1)
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=output.parent, delete=False) as stream:
        pending = Path(stream.name)
    try:
        pending.write_text(page, encoding="utf-8")
        pending.replace(output)
    finally:
        pending.unlink(missing_ok=True)
