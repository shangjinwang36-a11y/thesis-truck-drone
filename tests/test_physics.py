"""IGP、能耗、成本、接机窗口的数值断言。"""

import math

import pytest

from td_synhgs.params import load_params
from td_synhgs.physics import (
    SpeedChange,
    congestion_epsilon,
    cruise_kwh,
    hover_kwh,
    hover_limit_s,
    igp_distance,
    igp_travel_time,
    latest_departure,
    power_kw,
    range_m,
    rendezvous_window,
    total_cost,
    window_feasible,
)
from td_synhgs.solomon import compute_mass_scale, load_instance


def test_range_and_power_match_the_locked_formulas():
    p = load_params()
    assert range_m(0, p) == pytest.approx(22500)
    assert range_m(2, p) == pytest.approx(22500 - 1875 * 2)
    assert range_m(4, p) == pytest.approx(15000)
    assert power_kw(0, p) == pytest.approx(4 / 3)
    assert power_kw(3, p) == pytest.approx(4 / 3 + 3 / 6)


def test_cruise_and_hover_are_charged_per_segment_payload():
    p = load_params()
    # 满载参考航程整段飞完，耗电正好是电池容量 0.50 kWh。
    assert cruise_kwh(range_m(2, p), 2, p) == pytest.approx(0.50)
    assert hover_kwh(3600, 0, p) == pytest.approx(4 / 3)
    e1 = cruise_kwh(1875, 2, p)
    e2 = cruise_kwh(22500, 0, p)
    assert e1 == pytest.approx(0.50 * 1875 / (22500 - 3750))
    assert e2 == pytest.approx(0.50)
    assert e1 + e2 == pytest.approx(0.55)


def test_cost_formula_coefficients():
    p = load_params()
    # 基准组 ε=1，所以 L_ε = L_T。1.277 乘的是卡车拥堵加权里程，不是无人机里程。
    value = total_cost(truck_km=10, congestion_km=10, duty_seconds=3600, energy_kwh=0.9, p=p)
    assert value == pytest.approx(0.40 * 10 + 1.277 * 10 + 50.75 + 0.731)
    assert congestion_epsilon(8.4, 12.0, 0.0) == pytest.approx(1.0)
    assert congestion_epsilon(8.4, 12.0, 1.0) == pytest.approx(1.0 + max(0.0, 1.0 - 8.4 / 12.0))
    assert congestion_epsilon(12.0, 12.0, 0.5) == pytest.approx(1.0)


def test_igp_crosses_a_period_by_deducting_distance_first():
    # 600 s 之前 10 m/s，之后 5 m/s。550 s 出发，路程 1000 m。
    def speed_at(t):
        if t < 600:
            return SpeedChange(10.0, 600.0)
        return SpeedChange(5.0, 1e9)

    travel = igp_travel_time(550, 1000, speed_at)
    # 前 50 s 走 500 m，剩余 500 m 用 5 m/s，再 100 s。合计 150 s，到达 700。
    assert travel == pytest.approx(150)
    assert 550 + travel == pytest.approx(700)
    # 整段落在后一时段。
    assert igp_travel_time(600, 1000, speed_at) == pytest.approx(200)
    # 给定 150 s，从 550 s 出发应正好走完 1000 m。
    assert igp_distance(550, 150, speed_at) == pytest.approx(1000)


def test_igp_is_fifo():
    def speed_at(t):
        if t < 600:
            return SpeedChange(10.0, 600.0)
        if t < 1200:
            return SpeedChange(4.0, 1200.0)
        return SpeedChange(12.0, 1e9)

    arrivals = [depart + igp_travel_time(depart, 5000, speed_at) for depart in (100, 100.5, 550, 590, 600, 1190)]
    assert arrivals == sorted(arrivals)
    for earlier, later in zip(arrivals, arrivals[1:]):
        assert later >= earlier - 1e-9


def test_rendezvous_window_uses_ground_service_only():
    # g=50 只含地面送货，σ=30。最晚离站 = 1000+50+120 = 1170。
    # W 很大时 U = 1170-30 = 1140，L = max(1000, 1100) = 1100。
    lower, upper, d_bar = rendezvous_window(1000, 50, 1100, 120, 30, hover_limit=1e9)
    assert d_bar == pytest.approx(1170)
    assert latest_departure(1000, 50, 120) == pytest.approx(1170)
    assert lower == pytest.approx(1100)
    assert upper == pytest.approx(1140)
    assert window_feasible(1000, 50, 1100, 120, 30, hover_limit=1e9)
    # W=20 时 U = min(1140, 1100+20) = 1120。
    _, bound, _ = rendezvous_window(1000, 50, 1100, 120, 30, hover_limit=20)
    assert bound == pytest.approx(1120)
    # 无人机 1160 才到，晚于 1140。
    assert not window_feasible(1000, 50, 1160, 120, 30, hover_limit=1e9)
    low, up, _ = rendezvous_window(1000, 50, 1160, 120, 30, hover_limit=1e9)
    assert low == pytest.approx(1160)
    assert up == pytest.approx(1140)
    assert low > up
    p = load_params()
    # W = 3600*(0.20-0.05-0.01)/(4/3) = 378 s。
    assert hover_limit_s(0.20, 0.01, p) == pytest.approx(3600 * 0.14 / (4 / 3))
    assert power_kw(0, p) == pytest.approx(4 / 3)


def test_k_is_40_4_over_mean_of_three_solomon_50_demands():
    scale = compute_mass_scale()
    assert scale.demand_50 == {"C101": 860, "R101": 721, "RC101": 970}
    assert scale.demand_100["C101"] == 1810
    assert scale.demand_100["R101"] == 1458
    assert scale.demand_100["RC101"] == 1724
    q_bar = (860 + 721 + 970) / 3
    assert scale.q_bar_50 == pytest.approx(q_bar)
    assert scale.k == pytest.approx(40.4 / q_bar)
    assert scale.k == pytest.approx(606 / 12755)
    for group, demand in scale.demand_50.items():
        assert scale.mass_50_kg[group] == pytest.approx(scale.k * demand)
    # 100 客户用同一个 k，实际总重对照参考值 80.8 kg，不把参考值写回 k。
    assert scale.mean_mass_100_kg == pytest.approx(scale.k * (1810 + 1458 + 1724) / 3)
    assert scale.mean_mass_100_kg != pytest.approx(80.8)
    inst = load_instance("R101-50")
    assert inst.demand_sum == 721
    assert len(inst.customers) == 50
    masses = [scale.k * c.demand for c in inst.customers]
    assert sum(masses) == pytest.approx(scale.mass_50_kg["R101"])
    assert max(masses) < 20
    assert math.isclose(sum(scale.mass_50_kg.values()) / 3, 40.4)
