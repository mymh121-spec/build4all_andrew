"""최소 디지털 트윈 프로토타입: 가상 로봇팔을 구동하고 센서값을 JSON 텔레메트리로 출력한다.

사용법:
    python twin/run_twin.py            # 헤드리스, 텔레메트리 출력
    python twin/run_twin.py --viewer   # MuJoCo 뷰어 창 표시
"""
import argparse
import json
import math
import time
from pathlib import Path

import mujoco
from simulation import check_state, duration, step_budget

MODEL = Path(__file__).with_name("arm.xml")


def telemetry(model, data):
    s = {mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_SENSOR, i): None
         for i in range(model.nsensor)}
    for i, name in enumerate(s):
        adr, dim = model.sensor_adr[i], model.sensor_dim[i]
        v = data.sensordata[adr:adr + dim]
        s[name] = [round(float(x), 4) for x in v] if dim > 1 else round(float(v[0]), 4)
    return {"t": round(data.time, 3), **s}


def command(t):
    """목표 관절각(라디안): 사인파로 흔든다."""
    return 0.8 * math.sin(t), 1.2 * math.sin(1.5 * t)


def step(model, data):
    data.ctrl[:] = command(data.time)
    mujoco.mj_step(model, data)
    check_state(data)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--viewer", action="store_true")
    ap.add_argument("--seconds", type=duration, help="시뮬레이션 시간(초). 기본값은 헤드리스 5초, 뷰어는 창을 닫을 때까지")
    args = ap.parse_args()

    model = mujoco.MjModel.from_xml_string(MODEL.read_text(encoding="utf-8"))
    data = mujoco.MjData(model)

    if args.viewer:
        from mujoco import viewer
        remaining = step_budget(args.seconds, model.opt.timestep) if args.seconds is not None else None
        with viewer.launch_passive(model, data) as v:
            while remaining != 0 and v.is_running():
                step(model, data)
                v.sync()
                time.sleep(model.opt.timestep)
                if remaining is not None:
                    remaining -= 1
        return

    next_print = 0.0
    seconds = args.seconds if args.seconds is not None else 5.0
    while data.time < seconds:
        step(model, data)
        if data.time >= next_print:
            print(json.dumps(telemetry(model, data)))
            next_print += 0.5


if __name__ == "__main__":
    main()
