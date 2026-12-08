"""IGP 行程时间、能耗、成本与接机窗口。公式按确定稿原式，不改系数。"""

from __future__ import annotations

import time
from dataclasses import dataclass

from .deadline import DeadlineExceeded, active_limit
from .params import Params


def range_m(mass_kg: float, p: Params) -> float:
    """R(m) = 22500 - 1875 m ，单位米。"""
    return p.range_intercept_m - p.range_slope * mass_kg


def power_kw(mass_kg: float, p: Params) -> float:
    """P(m) = 4/3 + m/6 ，单位 kW。"""
    return p.power_intercept_kw + p.power_slope * mass_kg


def cruise_kwh(distance_m: float, mass_kg: float, p: Params) -> float:
    """巡航耗电 0.50 * d / R(m) kWh。d 为米。"""
    r = range_m(mass_kg, p)
    if r <= 1e-9 or distance_m < 0:
        return float("inf")
    return p.battery_kwh * distance_m / r


def hover_kwh(seconds: float, mass_kg: float, p: Params) -> float:
    """悬停耗电 P(m) * t / 3600 kWh。"""
    if seconds < 0:
        return float("inf")
    return power_kw(mass_kg, p) * seconds / 3600.0


def congestion_epsilon(speed_mps: float, free_flow_mps: float, beta: float) -> float:
    """基准组 β=0 时 ε=1。灵敏度 ε=1+β max(0, 1-v/v0)，v0 为该路等级自由流。"""
    if beta <= 0.0 or free_flow_mps <= 1e-12:
        return 1.0
    return 1.0 + beta * max(0.0, 1.0 - speed_mps / free_flow_mps)


def total_cost(truck_km: float, congestion_km: float, duty_seconds: float, energy_kwh: float, p: Params) -> float:
    """C = 0.40 L_T + 1.277 L_ε + 50.75 T/3600 + 0.731 E/0.90。

    L_T 为卡车实际里程（km）。L_ε 为拥堵加权卡车里程（km）。
    T 为各司机工时之和（秒）。E 为无人机耗电（kWh）。
    """
    return (
        p.cost_truck_per_km * truck_km
        + p.cost_fuel_per_km * congestion_km
        + p.cost_labor_per_hour * duty_seconds / 3600.0
        + p.cost_elec_per_kwh * energy_kwh / p.charge_efficiency
    )


@dataclass(frozen=True)
class SpeedChange:
    """某一时刻之后速度保持不变，直到 next_t。"""

    speed_mps: float
    next_t: float


def igp_travel_time(depart_s: float, distance_m: float, speed_at) -> float:
    """Ichoua–Gendreau–Potvin (2003) 分段常速。

    speed_at(t) 返回 SpeedChange：从 t 起的速度，以及该速度失效的时刻。
    时段内匀速；跨时段先扣已驶里程，剩余改用新时段速度。速度为正时满足 FIFO。
    """
    if distance_m <= 1e-12:
        return 0.0
    if distance_m < 0:
        return float("inf")
    remaining = distance_m
    t = depart_s
    elapsed = 0.0
    limit = active_limit()
    for _ in range(100000):
        if limit is not None and time.perf_counter() >= limit:
            raise DeadlineExceeded()
        change = speed_at(t)
        v = change.speed_mps
        if v <= 1e-12:
            return float("inf")
        horizon = change.next_t
        if horizon <= t:
            horizon = t + 1e-6
        dt_room = horizon - t
        dist_room = v * dt_room
        if dist_room >= remaining - 1e-9:
            dt = remaining / v
            return elapsed + dt
        remaining -= dist_room
        elapsed += dt_room
        t = horizon
    return float("inf")


def igp_distance(depart_s: float, duration_s: float, speed_at) -> float:
    """给定出发时刻与可用时长，按同一 IGP 规则能驶过的里程。"""
    if duration_s <= 1e-12:
        return 0.0
    remain_t = duration_s
    t = depart_s
    covered = 0.0
    for _ in range(100000):
        change = speed_at(t)
        v = change.speed_mps
        if v <= 1e-12:
            return covered
        horizon = change.next_t
        if horizon <= t:
            horizon = t + 1e-6
        dt_room = min(horizon - t, remain_t)
        covered += v * dt_room
        remain_t -= dt_room
        t += dt_room
        if remain_t <= 1e-12:
            return covered
    return covered


def latest_departure(arrival_s: float, g_s: float, extra_dwell_s: float) -> float:
    """最晚离站 = A + g + 120 秒。g 只是本站地面送货时长。"""
    return arrival_s + g_s + extra_dwell_s


def hover_limit_s(energy_kwh: float, remaining_kwh: float, p: Params) -> float:
    """可悬停秒数 W = 3600 (b - 0.05 - E0) / P0。P0 为空载悬停功率。"""
    p0 = power_kw(0.0, p)
    if p0 <= 1e-12:
        return float("-inf")
    return 3600.0 * (energy_kwh - p.reserve_kwh - remaining_kwh) / p0


def rendezvous_window(
    arrival_s: float,
    g_s: float,
    drone_arrival_s: float,
    extra_dwell_s: float,
    recovery_s: float,
    hover_limit: float = float("inf"),
) -> tuple[float, float, float]:
    """接机窗口。返回 (L, U, 最晚离站)。

    g 为本站地面服务，σ 为接机用时。
    L = max(A, a)，U = min(最晚离站 - σ, a + W)。
    """
    d_bar = latest_departure(arrival_s, g_s, extra_dwell_s)
    lower = max(arrival_s, drone_arrival_s)
    upper = min(d_bar - recovery_s, drone_arrival_s + hover_limit)
    return lower, upper, d_bar


def window_feasible(
    arrival_s: float,
    g_s: float,
    drone_arrival_s: float,
    extra_dwell_s: float,
    recovery_s: float,
    hover_limit: float = float("inf"),
) -> bool:
    lower, upper, _ = rendezvous_window(
        arrival_s, g_s, drone_arrival_s, extra_dwell_s, recovery_s, hover_limit
    )
    return lower <= upper + 1e-9
