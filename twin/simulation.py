"""시뮬레이션의 시간 입력과 수치 상태를 공통으로 검사한다."""
import argparse
import math
from fractions import Fraction

import mujoco
import numpy as np


def duration(value):
    seconds = float(value)
    if not math.isfinite(seconds) or seconds < 0:
        raise argparse.ArgumentTypeError("duration must be finite and non-negative")
    return seconds


def step_budget(seconds, timestep):
    # 예: 10.54초 / 0.002초가 이진 부동소수점에서 5269.999...가 되는 경우.
    return Fraction(str(seconds)) // Fraction(str(timestep))


def check_state(data):
    for index in np.flatnonzero(data.warning.number):
        raise FloatingPointError(mujoco.mjtWarning(int(index)).name)
    if not math.isfinite(data.time):
        raise FloatingPointError("non-finite time")
    for name in ("qpos", "qvel", "qacc", "ctrl", "sensordata"):
        if not np.isfinite(getattr(data, name)).all():
            raise FloatingPointError(f"non-finite {name}")
