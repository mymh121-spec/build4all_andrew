"""두 로봇의 시뮬레이션용 잔량 모델. 단위는 배터리 용량의 퍼센트다."""

import math
from dataclasses import dataclass, field

LOW_PERCENT = 25.0
RESUME_PERCENT = 85.0
CHARGE_PER_SECOND = 0.6


@dataclass(frozen=True)
class Power:
    idle_w: float
    drive_w_per_mps: float
    tow_w_per_mps: float
    turn_w_per_rad_s: float
    lift_w_per_mps: float

    def watts(self, speed, turn_rate, mast_speed, towing):
        drive = self.tow_w_per_mps if towing else self.drive_w_per_mps
        return (self.idle_w + abs(speed) * drive + abs(turn_rate) * self.turn_w_per_rad_s
                + abs(mast_speed) * self.lift_w_per_mps)


@dataclass(frozen=True)
class Pack:
    pack_id: str
    nominal_voltage_v: float
    capacity_ah: float
    health_pct: float
    initial_soc_pct: float
    low_pct: float
    resume_pct: float
    charge_power_w: float
    power: Power

    def __post_init__(self):
        if not 0 < self.low_pct < self.resume_pct <= 100:
            raise ValueError("충전 시작 기준은 0%보다 크고 복귀 기준보다 작아야 합니다.")
        if not math.isfinite(self.energy_wh) or self.energy_wh <= 0:
            raise ValueError("유효 용량을 확인하세요.")

    @property
    def energy_wh(self):
        return self.nominal_voltage_v * self.capacity_ah * self.health_pct / 100


@dataclass
class Battery:
    percent: float = 100.0
    pack: Pack | None = None
    cycles: int = field(default=0, init=False)
    charged: float = field(default=0.0, init=False)
    used: float = field(default=0.0, init=False)

    def __post_init__(self):
        if not math.isfinite(self.percent) or not 0 <= self.percent <= 100:
            raise ValueError("로봇 배터리 잔량은 0~100% 범위여야 합니다.")

    def discharge(self, dt, speed, turn_rate, mast_speed, towing):
        if self.pack:
            watts = self.pack.power.watts(speed, turn_rate, mast_speed, towing)
            rate = watts / self.pack.energy_wh / 36  # W → %/초
        else:
            rate = 0.003 + speed * (0.30 if towing else 0.20) + 0.018 * abs(turn_rate) + 0.32 * abs(mast_speed)
        used = min(self.percent, dt * rate)
        self.percent -= used
        self.used += used

    @property
    def low_pct(self):
        return self.pack.low_pct if self.pack else LOW_PERCENT

    @property
    def resume_pct(self):
        return self.pack.resume_pct if self.pack else RESUME_PERCENT

    def charge(self, dt):
        rate = self.pack.charge_power_w / self.pack.energy_wh / 36 if self.pack else CHARGE_PER_SECOND
        gained = min(max(0.0, self.resume_pct - self.percent), rate * dt)
        self.percent += gained
        self.charged += gained

    def report(self):
        row = dict(percent=round(self.percent, 4), cycles=self.cycles,
                   used_pct=round(self.used, 4), charged_pct=round(self.charged, 4))
        if self.pack:
            row.update(pack_id=self.pack.pack_id, nominal_voltage_v=self.pack.nominal_voltage_v,
                       capacity_ah=self.pack.capacity_ah, health_pct=self.pack.health_pct,
                       usable_wh=round(self.pack.energy_wh, 6),
                       remaining_wh=round(self.pack.energy_wh * self.percent / 100, 6),
                       used_wh=round(self.pack.energy_wh * self.used / 100, 6),
                       charged_wh=round(self.pack.energy_wh * self.charged / 100, 6))
        return row
