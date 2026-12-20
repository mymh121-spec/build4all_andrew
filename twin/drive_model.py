"""Identify a first-order tracked drive model from a uniform, timed command log."""

import argparse
import csv
import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path

import mujoco
import numpy as np
from build_scene import TRACK_Y, WHEEL_R, WHEEL_X
from fleet_scene import robot

DT = .05
FIELDS = ("t_s", "cmd_m_s", "cmd_rad_s", "speed_m_s", "yaw_rad_s")


@dataclass(frozen=True)
class Response:
    gain: float = 1.
    lag_s: float = 0.
    deadband: float = 0.

    def __post_init__(self):
        if not (0 < self.gain < math.inf and 0 <= self.lag_s < math.inf and 0 <= self.deadband < math.inf):
            raise ValueError("응답 계수를 확인하세요.")

    def predict(self, prev, command, dt):
        a = math.exp(-dt / self.lag_s) if self.lag_s else 0.
        drive = np.sign(command) * np.maximum(0., np.abs(command) - self.deadband)
        return a * prev + (1 - a) * self.gain * drive


@dataclass(frozen=True)
class Drive:
    speed: Response = Response()
    yaw: Response = Response()


def read_model(path):
    raw = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(raw, dict) or raw.get("format") != "drive-response-v1":
        raise ValueError("drive-response-v1 파일이 필요합니다.")
    try:
        axes = {}
        for key in ("speed", "yaw"):
            values = raw["model"][key]
            axes[key] = Response(*(float(values[k]) for k in ("gain", "lag_s", "deadband")))
        return Drive(**axes)
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError("speed와 yaw의 gain, lag_s, deadband를 확인하세요.") from error


def course(starts, obstacles=()):
    """Use the warehouse robots and wheel actuators on a clear test floor."""
    spec = mujoco.MjSpec.from_string(
        '<mujoco><option timestep=".002" integrator="implicitfast"/>'
        '<worldbody><geom name="floor" type="plane" size="10 10 .1" friction="1.2 .02 .002"/>'
        '</worldbody></mujoco>')
    for i, (x, y, yaw) in enumerate(starts, 1):
        child = robot((x, y))
        child.body("base").quat = [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
        spec.attach(child, frame=spec.worldbody.add_frame(), prefix=f"R{i}_")
    for i, (x, y, hx, hy) in enumerate(obstacles):
        body = spec.worldbody.add_body(name=f"barrier{i}", mocap=True, pos=[x, y, 1.])
        body.add_geom(name=f"wall{i}", type=mujoco.mjtGeom.mjGEOM_BOX, size=[hx, hy, 1.])
    return spec.compile()


class Chassis:
    def __init__(self, model, data, idx):
        name = f"R{idx}_"
        self.body = data.body(name + "base")
        self.velocity = data.sensor(name + "base_vel").data
        self.gyro = data.sensor(name + "base_gyro").data
        self.wheels = [[model.actuator(f"{name}drive_{s}{i}").id for i in range(len(WHEEL_X))]
                       for s in ("L", "R")]
        self.ctrl = data.ctrl

    def command(self, speed, turn):
        self.ctrl[self.wheels[0]] = (speed - turn * TRACK_Y) / WHEEL_R
        self.ctrl[self.wheels[1]] = (speed + turn * TRACK_Y) / WHEEL_R

    def state(self):
        x, y = self.body.xpos[:2]
        c, s = self.body.xmat[0], self.body.xmat[3]
        return (float(x), float(y), math.atan2(s, c),
                float(c * self.velocity[0] + s * self.velocity[1]), float(self.gyro[2]))


def collect():
    model = course([(0., 0., 0.)])
    data = mujoco.MjData(model)
    base = Chassis(model, data, 1)
    steps = round(DT / model.opt.timestep)
    mujoco.mj_step(model, data, nstep=steps * 20)
    rows = []
    # Command at t acts on [t, t + dt). Last four steps are unseen during fitting.
    for v, w in [(0, 0), (.55, 0), (0, 0), (-.3, 0), (0, .3), (0, 1.4),
                 (0, 0), (0, -1.), (.35, .65), (.4, -.8), (-.18, 1.25), (0, 0)]:
        for _ in range(24):
            mujoco.mj_forward(model, data)
            rows.append([len(rows) * DT, v, w, *base.state()[3:]])
            base.command(v, w)
            mujoco.mj_step(model, data, nstep=steps)
    mujoco.mj_forward(model, data)
    rows.append([len(rows) * DT, 0, 0, *base.state()[3:]])
    return np.array(rows)


def rmse(error):
    return float(np.sqrt(np.mean(error ** 2)))


def identify(rows):
    if rows.ndim != 2 or rows.shape[1] != 5 or len(rows) < 31 or not np.isfinite(rows).all():
        raise ValueError("유한한 값으로 구성된 5열 로그가 31행 이상 필요합니다.")
    dt = float(rows[1, 0] - rows[0, 0])
    if dt <= 0 or not np.allclose(np.diff(rows[:, 0]), dt, rtol=1e-4, atol=1e-9):
        raise ValueError("측정 시간 간격이 일정해야 합니다.")
    n = (len(rows) - 1) * 2 // 3
    model, errors = {}, {}
    for j, key in enumerate(("speed", "yaw")):
        u, y = rows[:-1, j + 1], rows[:, j + 3]
        candidates = []
        if np.ptp(u[:n]) < 1e-6:
            raise ValueError(f"{key} 명령의 변화가 부족합니다.")
        for dead in np.linspace(0, .45 * np.max(abs(u[:n])), 31):
            active = np.sign(u[:n]) * np.maximum(0, abs(u[:n]) - dead)
            matrix = np.column_stack((y[:n], active))
            (a, b), _, rank, _ = np.linalg.lstsq(matrix, y[1:n+1], rcond=None)
            if rank != 2 or a >= 1 or b <= 0:
                continue
            if a < 0:
                a, b = 0., active @ y[1:n+1] / (active @ active)
                if b <= 0:
                    continue
            fit = Response(float(b / (1-a)), -dt / math.log(a) if a else 0., float(dead))
            candidates.append((rmse(fit.predict(y[:n], u[:n], dt) - y[1:n+1]), fit))
        if not candidates:
            raise ValueError(f"{key}의 안정적인 응답을 추정할 수 없습니다.")
        _, fit = min(candidates, key=lambda item: item[0])
        # Roll forward the entire holdout using only the measured starting speed.
        prediction = [y[n]]
        for command in u[n:]:
            prediction.append(fit.predict(prediction[-1], command, dt))
        model[key] = asdict(fit)
        errors[key] = {"nominal_rmse": rmse(u[n:] - y[n+1:]),
                       "fit_rmse": rmse(np.array(prediction[1:]) - y[n+1:])}
    return {"format": "drive-response-v1", "dt_s": dt, "train_steps": n,
            "holdout_steps": len(rows) - 1 - n, "model": model, "holdout": errors}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--csv", type=Path, help="외부 측정 로그. 생략하면 MuJoCo에서 측정")
    parser.add_argument("--output", type=Path, default=Path("real2sim-local/drive"))
    args = parser.parse_args()
    try:
        if args.csv:
            with args.csv.open(encoding="utf-8-sig", newline="") as source:
                reader = csv.reader(source)
                if next(reader, []) != list(FIELDS):
                    raise ValueError(",".join(FIELDS) + " 순서의 열이 필요합니다.")
                rows = np.array(list(reader), dtype=float)
        else:
            rows = collect()
        report = identify(rows)
        report["source"] = "external_csv" if args.csv else f"MuJoCo {mujoco.__version__}"
        args.output.mkdir(parents=True, exist_ok=True)
        if not args.csv:
            np.savetxt(args.output / "response.csv", rows, delimiter=",", header=",".join(FIELDS), comments="")
        path = args.output / "model.json"
        if args.csv and path.resolve() == args.csv.resolve():
            raise ValueError("입력과 출력 경로가 같습니다.")
        path.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
        print(path, report)
    except (ValueError, OSError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
