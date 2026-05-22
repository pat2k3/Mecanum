import math
from dataclasses import dataclass
from typing import List, Tuple


@dataclass
class RobotParams:
    wheel_radius_m: float = 0.050
    wheel_base_m: float = 0.135
    track_width_m: float = 0.210
    counts_per_rev: float = 985.5
    max_wheel_rpm_init: float = 75.0
    max_wheel_rpm_fast: float = 87.0

    @property
    def lx(self) -> float:
        return self.wheel_base_m / 2.0

    @property
    def ly(self) -> float:
        return self.track_width_m / 2.0

    @property
    def k(self) -> float:
        return self.lx + self.ly

    @property
    def rad_per_count(self) -> float:
        return 2.0 * math.pi / self.counts_per_rev


class MecanumRobot:
    """
    Wheel order:
      0 = FL
      1 = FR
      2 = RL
      3 = RR

    Body convention:
      vx > 0 forward
      vy > 0 left
      wz > 0 counter-clockwise / turn left

    Hiện tại xe dùng NAV kiểu non-holonomic:
      vx + wz
      vy = 0
    """

    def __init__(self, params: RobotParams | None = None):
        self.params = params if params is not None else RobotParams()

    def twist_to_wheel_rad_s(self, vx: float, vy: float, wz: float) -> List[float]:
        r = self.params.wheel_radius_m
        k = self.params.k

        fl = (vx - vy - k * wz) / r
        fr = (vx + vy + k * wz) / r
        rl = (vx + vy - k * wz) / r
        rr = (vx - vy + k * wz) / r

        return [fl, fr, rl, rr]

    def twist_to_wheel_rpm(self, vx: float, vy: float, wz: float) -> List[float]:
        wheel_rad_s = self.twist_to_wheel_rad_s(vx, vy, wz)
        return [w * 60.0 / (2.0 * math.pi) for w in wheel_rad_s]

    def clamp_wheel_rpm(self, wheel_rpm: List[float], fast_mode: bool = False) -> List[float]:
        limit = self.params.max_wheel_rpm_fast if fast_mode else self.params.max_wheel_rpm_init

        max_abs = max(abs(w) for w in wheel_rpm) if wheel_rpm else 0.0
        if max_abs <= limit or max_abs == 0.0:
            return wheel_rpm

        scale = limit / max_abs
        return [w * scale for w in wheel_rpm]

    def wheel_rad_s_to_twist(self, fl: float, fr: float, rl: float, rr: float) -> Tuple[float, float, float]:
        r = self.params.wheel_radius_m
        k = self.params.k

        vx = (r / 4.0) * (fl + fr + rl + rr)
        vy = (r / 4.0) * (-fl + fr + rl - rr)
        wz = (r / (4.0 * k)) * (-fl + fr - rl + rr)

        return vx, vy, wz

    def counts_to_wheel_angle_rad(self, counts: int) -> float:
        return counts * self.params.rad_per_count

    def delta_counts_to_wheel_rad_s(self, delta_counts: int, dt_sec: float) -> float:
        if dt_sec <= 0.0:
            return 0.0
        return (delta_counts * self.params.rad_per_count) / dt_sec

    def counts_list_to_wheel_angles_rad(self, counts: List[int]) -> List[float]:
        return [self.counts_to_wheel_angle_rad(c) for c in counts]

    def delta_counts_list_to_wheel_rad_s(self, delta_counts: List[int], dt_sec: float) -> List[float]:
        return [self.delta_counts_to_wheel_rad_s(dc, dt_sec) for dc in delta_counts]
