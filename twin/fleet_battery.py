"""두 로봇의 시뮬레이션용 잔량 모델. 단위는 배터리 용량의 퍼센트다."""

import math
from dataclasses import dataclass, field

LOW_PERCENT = 25.0
RESUME_PERCENT = 85.0
CHARGE_PER_SECOND = 0.6


@dataclass
class Battery:
    percent: float = 100.0
    cycles: int = field(default=0, init=False)
    charged: float = field(default=0.0, init=False)
    used: float = field(default=0.0, init=False)

    def __post_init__(self):
        if not math.isfinite(self.percent) or not 0 <= self.percent <= 100:
            raise ValueError("로봇 배터리 잔량은 0~100% 범위여야 합니다.")

    def discharge(self, dt, speed, turn_rate, mast_speed, towing):
        rate = 0.003 + speed * (0.30 if towing else 0.20) + 0.018 * abs(turn_rate) + 0.32 * abs(mast_speed)
        used = min(self.percent, dt * rate)
        self.percent -= used
        self.used += used

    def charge(self, dt):
        gained = min(max(0.0, RESUME_PERCENT - self.percent), CHARGE_PER_SECOND * dt)
        self.percent += gained
        self.charged += gained

    def report(self):
        return dict(percent=round(self.percent, 4), cycles=self.cycles,
                    used_pct=round(self.used, 4), charged_pct=round(self.charged, 4))
