"""读取 configs/scenario.yaml。确定稿已写明的数值以该文件为准。"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_CONFIG = ROOT / "configs" / "scenario.yaml"


def _clock_to_sec(text: str) -> float:
    hour, minute = text.split(":")
    return (int(hour) - 8) * 3600 + int(minute) * 60


@dataclass(frozen=True)
class Params:
    horizon_s: float
    drones_per_truck: int
    parking_slots: int
    operation_pads: int
    spare_batteries: int
    fleet_50: tuple[int, int]
    fleet_100: tuple[int, int]
    truck_kg: float
    drone_kg: float
    drone_mps: float
    arterial_mps: float
    branch_mps: float
    period_s: float
    speed_factors: tuple[tuple[float, float, float], ...]
    ground_s: float
    preflight_s: float
    takeoff_s: float
    drone_delivery_s: float
    recovery_s: float
    swap_s: float
    extra_dwell_s: float
    dwell_sensitivity_s: tuple[float, ...]
    battery_kwh: float
    reserve_kwh: float
    range_intercept_m: float
    range_slope: float
    power_intercept_kw: float
    power_slope: float
    cost_truck_per_km: float
    cost_fuel_per_km: float
    congestion_beta: float
    cost_labor_per_hour: float
    cost_elec_per_kwh: float
    charge_efficiency: float
    event_amplitude: float
    event_sensitivity: tuple[float, ...]
    event_duration_s: float
    event_groups: int
    event_group_size: int
    obs_interval_s: float
    eta_trigger_s: float
    slack_trigger_s: float
    energy_trigger_kwh: float
    budgets_s: tuple[float, ...]
    fast_verify_fraction: float
    final_reserve_fraction: float
    beam_k: int
    offline_name: str
    time_limit_50_s: float
    time_limit_100_s: float
    mu: int
    lam: int
    dev_instance: str
    dev_seeds: tuple[int, ...]
    target_mean_mass_50_kg: float
    reference_mean_mass_100_kg: float
    solomon_unit_m: float
    grid_spacing_m: float
    access_merge_m: float
    formal_seeds: tuple[int, ...]
    preexperiment_seeds: tuple[int, ...]

    def fleet_for(self, n_customers: int) -> tuple[int, int]:
        if n_customers <= 50:
            return self.fleet_50
        if n_customers <= 100:
            return self.fleet_100
        raise ValueError(f"确定稿只给出 50 与 100 客户的车队规模，收到 {n_customers}")

    def time_limit_for(self, n_customers: int) -> float:
        if n_customers <= 50:
            return self.time_limit_50_s
        return self.time_limit_100_s

    def period_factor(self, t_s: float) -> float:
        if t_s < 0:
            t_s = 0.0
        for start, end, factor in self.speed_factors:
            if start <= t_s < end:
                return factor
        if t_s >= self.horizon_s:
            return self.speed_factors[-1][2]
        return self.speed_factors[-1][2]

    def next_period_boundary(self, t_s: float) -> float:
        if t_s >= self.horizon_s:
            return t_s + self.period_s
        k = int(t_s // self.period_s) + 1
        return min(self.horizon_s, k * self.period_s)


def load_params(path: Path | None = None) -> Params:
    cfg_path = path or DEFAULT_CONFIG
    with cfg_path.open(encoding="utf-8") as fh:
        raw = yaml.safe_load(fh)
    factors = tuple(
        (_clock_to_sec(item["start"]), _clock_to_sec(item["end"]), float(item["factor"]))
        for item in raw["planning_speed"]["factors"]
    )
    ops = raw["operations_s"]
    bat = raw["battery"]
    en = raw["energy"]
    cost = raw["cost"]
    ev = raw["events"]
    online = raw["online"]
    off = raw["offline"]
    eng = raw["engineering"]
    return Params(
        horizon_s=float(raw["shift"]["horizon_min"]) * 60.0,
        drones_per_truck=int(raw["fleet"]["drones_per_truck"]),
        parking_slots=int(raw["fleet"]["parking_slots_per_truck"]),
        operation_pads=int(raw["fleet"]["operation_pads_per_truck"]),
        spare_batteries=int(raw["fleet"]["spare_batteries_per_truck"]),
        fleet_50=(int(raw["fleet"]["customers_50"]["trucks"]), int(raw["fleet"]["customers_50"]["drones"])),
        fleet_100=(int(raw["fleet"]["customers_100"]["trucks"]), int(raw["fleet"]["customers_100"]["drones"])),
        truck_kg=float(raw["capacity"]["truck_kg"]),
        drone_kg=float(raw["capacity"]["drone_kg"]),
        drone_mps=float(raw["drone"]["cruise_kmh"]) * 1000.0 / 3600.0,
        arterial_mps=float(raw["free_flow"]["arterial_mps"]),
        branch_mps=float(raw["free_flow"]["branch_mps"]),
        period_s=float(raw["planning_speed"]["period_min"]) * 60.0,
        speed_factors=factors,
        ground_s=float(ops["ground_delivery"]),
        preflight_s=float(ops["preflight"]),
        takeoff_s=float(ops["takeoff"]),
        drone_delivery_s=float(ops["drone_delivery"]),
        recovery_s=float(ops["recovery"]),
        swap_s=float(ops["battery_swap"]),
        extra_dwell_s=float(raw["dwell"]["extra_stop_s"]),
        dwell_sensitivity_s=tuple(float(x) for x in raw["dwell"]["sensitivity_s"]),
        battery_kwh=float(bat["capacity_kwh"]),
        reserve_kwh=float(bat["reserve_kwh"]),
        range_intercept_m=float(en["range_intercept_m"]),
        range_slope=float(en["range_slope_m_per_kg"]),
        # P(m) = 4/3 + m/6。用精确分数，避免十进制写进 yaml 时被截断。
        power_intercept_kw=4.0 / 3.0,
        power_slope=1.0 / 6.0,
        cost_truck_per_km=float(cost["truck_per_km"]),
        cost_fuel_per_km=float(cost["fuel_per_km"]),
        congestion_beta=float(cost.get("congestion_beta", 0.0)),
        cost_labor_per_hour=float(cost["labor_per_hour"]),
        cost_elec_per_kwh=float(cost["electricity_per_kwh"]),
        charge_efficiency=float(cost["charge_efficiency"]),
        event_amplitude=float(ev["amplitude"]),
        event_sensitivity=tuple(float(x) for x in ev["sensitivity"]),
        event_duration_s=float(ev["duration_min"]) * 60.0,
        event_groups=int(ev["groups_per_seed"]),
        event_group_size=int(ev["group_size"]),
        obs_interval_s=float(online["observation_interval_s"]),
        eta_trigger_s=float(online["eta_cumulative_trigger_s"]),
        slack_trigger_s=float(online["departure_slack_trigger_s"]),
        energy_trigger_kwh=float(online["energy_margin_trigger_kwh"]),
        budgets_s=tuple(float(x) for x in online["budgets_s"]),
        fast_verify_fraction=float(online["fast_verify_fraction"]),
        final_reserve_fraction=float(online["final_check_reserve_fraction"]),
        beam_k=int(online["beam_k"]),
        offline_name=str(off["name"]),
        time_limit_50_s=float(off["time_limit_s"]["customers_50"]),
        time_limit_100_s=float(off["time_limit_s"]["customers_100"]),
        mu=int(off["mu"]),
        lam=int(off["lambda"]),
        dev_instance=str(off["development_instance"]),
        dev_seeds=tuple(int(x) for x in off["development_seeds"]),
        target_mean_mass_50_kg=float(raw["parcels"]["target_mean_mass_50_kg"]),
        reference_mean_mass_100_kg=float(raw["parcels"]["reference_mean_mass_100_kg"]),
        solomon_unit_m=float(eng["solomon_unit_m"]),
        grid_spacing_m=float(eng["grid_spacing_m"]),
        access_merge_m=float(eng["access_node_merge_m"]),
        formal_seeds=tuple(int(x) for x in eng["formal_seed_ids"]),
        preexperiment_seeds=tuple(int(x) for x in eng["preexperiment_seed_ids"]),
    )
