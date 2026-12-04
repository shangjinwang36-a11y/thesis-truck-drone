"""载荷、连续放飞、禁止跨车、事件实现表。"""

import pytest

from td_synhgs.network import Arc, Network, launch_legal, recovery_same_truck
from td_synhgs.params import load_params
from td_synhgs.physics import cruise_kwh, hover_kwh
from td_synhgs.plan import Customer, Plan, Sortie, Stop, TruckRoute, World
from td_synhgs.solomon import MassScale, compute_mass_scale
from td_synhgs.speeds import SpeedEvent, SpeedModel, build_events
from td_synhgs.simulate import simulate


def _line_world():
    """仓库与一个客户点由 10 km 主干相连。返回弧在测试里允许，用来核对能耗。"""
    p = load_params()
    arcs = {
        0: Arc(0, 0, 1, 10000, "arterial", 0, 0, 10000, 0, "H"),
        1: Arc(1, 1, 0, 10000, "arterial", 10000, 0, 0, 0, "H"),
    }
    net = Network(
        synthetic=True,
        nodes={0: (0.0, 0.0), 1: (10000.0, 0.0)},
        arcs=arcs,
        outgoing={0: [0], 1: [1]},
        incoming={1: [0], 0: [1]},
        turn_allowed={},
        turn_kind={},
        access={},
        corridors=[(0,), (1,)],
    )
    scale = compute_mass_scale()
    customers = {
        1: Customer(1, 8000.0, 500.0, 10, 1.0, 1),
        2: Customer(2, 10000.0, 0.0, 10, 1.0, 1),
    }
    return World(p, net, "LINE", 2, customers, 0, (0.0, 0.0), 1, 2, scale)


def test_launch_mileage_is_continuous_and_not_a_five_meter_lattice():
    assert launch_legal(0.0, 1000)
    assert launch_legal(1000.0, 1000)
    assert launch_legal(7.3, 1000)
    assert not launch_legal(-0.1, 1000)
    assert not launch_legal(1000.1, 1000)
    # 7.3 不能被当成 5 米格点修约。
    mileage = 7.3
    assert mileage == 7.3
    assert abs(mileage - round(mileage / 5) * 5) > 0.1


def test_cross_truck_recovery_is_rejected():
    assert recovery_same_truck(3, 3)
    assert not recovery_same_truck(3, 4)


def test_payload_limits_are_4kg_and_200kg():
    world = _line_world()
    p = world.params
    heavy = Customer(1, 10000, 3000, 10, 4.1, 1)
    world.customers[1] = heavy
    plan = Plan(
        "TD-SynHGS",
        "LINE",
        2,
        [
            TruckRoute(
                0,
                [Stop(2, True)],
                [Sortie(0, [1], 0, 0, 5000.0, 0)],
            )
        ],
    )
    result = simulate(plan, world, SpeedModel(p))
    assert "drone_payload" in result.violation_set()
    world.customers[1] = Customer(1, 10000, 3000, 10, 201.0, 1)
    world.customers[2] = Customer(2, 20000, 0, 10, 1.0, 2)
    ground = Plan("TD-SynHGS", "LINE", 2, [TruckRoute(0, [Stop(1, True), Stop(2, True)], [])])
    # 客户 1 改成地面直送，总重 202 kg。
    world.customers[1] = Customer(1, 0, 0, 10, 201.0, 0)
    result = simulate(ground, world, SpeedModel(p))
    assert "truck_capacity" in result.violation_set()


def test_sortie_energy_window_and_same_truck_recovery():
    world = _line_world()
    p = world.params
    mileage = 4321.5  # 故意不是 5 的倍数
    plan = Plan(
        "TD-SynHGS",
        "LINE",
        2,
        [TruckRoute(0, [Stop(2, True)], [Sortie(0, [1], 0, 0, mileage, 0)])],
    )
    result = simulate(plan, world, SpeedModel(p))
    assert result.feasible, result.violations
    assert result.traces[1].window, "接机窗口应被实际计算"
    window = result.traces[1].window[0]
    assert window["L"] <= window["r"] <= window["U"]
    # 客户 2 有地面送货，g=50。接机 30 s 不进入 g。最晚离站 = A+50+120。
    arrival = result.traces[1].arrival_s
    assert window["g"] == pytest.approx(50)
    assert window["sigma"] == pytest.approx(30)
    assert window["latest_departure"] == pytest.approx(arrival + 50 + 120)
    assert window["L"] == pytest.approx(max(arrival, window["drone_arrival"]))
    assert window["U"] == pytest.approx(min(window["latest_departure"] - 30, window["drone_arrival"] + window["W"]))
    launch = (mileage, 0.0)
    cust = (8000.0, 500.0)
    recover = (10000.0, 0.0)
    d1 = ((launch[0] - cust[0]) ** 2 + (launch[1] - cust[1]) ** 2) ** 0.5
    d2 = ((cust[0] - recover[0]) ** 2 + (cust[1] - recover[1]) ** 2) ** 0.5
    expected = (
        hover_kwh(p.takeoff_s, 1.0, p)
        + cruise_kwh(d1, 1.0, p)
        + hover_kwh(p.drone_delivery_s, 1.0, p)
        + cruise_kwh(d2, 0.0, p)
    )
    wait = window["r"] - window["drone_arrival"]
    expected += hover_kwh(wait, 0.0, p) + hover_kwh(p.recovery_s, 0.0, p)
    assert result.energy_kwh == pytest.approx(expected, rel=1e-9)
    assert result.drone_km == pytest.approx((d1 + d2) / 1000.0, rel=1e-9)
    # 放飞里程原样保留，没有收成 5 米格点。
    assert plan.trucks[0].sorties[0].launch_mileage == 4321.5


def test_two_customers_on_one_sortie_respect_payload_and_drop_mass():
    world = _line_world()
    # 第二名客户也由无人机送，卡车只在客户 2 的位置接机，客户 2 不地送。
    world.customers[2] = Customer(2, 9900, 100, 10, 1.5, 1)
    world.customers[1] = Customer(1, 9000, 100, 10, 2.0, 1)
    plan = Plan(
        "TD-SynHGS",
        "LINE",
        2,
        [TruckRoute(0, [Stop(2, False)], [Sortie(0, [1, 2], 0, 0, 8500.0, 0)])],
    )
    result = simulate(plan, world, SpeedModel(world.params))
    assert result.feasible, result.violations
    assert abs(2.0 + 1.5) <= 4
    # 超重组合不可行。
    world.customers[1] = Customer(1, 9000, 100, 10, 3.0, 1)
    result = simulate(plan, world, SpeedModel(world.params))
    assert "drone_payload" in result.violation_set()


def test_realized_table_hides_future_events_until_they_start():
    p = load_params()
    corridors = [(10, 11, 12, 13), (20, 21, 22)]
    events = build_events(corridors, seed=2, p=p, amplitude=0.15)
    assert len(events) == 1
    event = events[0]
    assert len(event.arc_ids) >= 2
    assert event.t_end_s - event.t_start_s == pytest.approx(20 * 60)
    assert event.multiplier == pytest.approx(1.15) or event.multiplier == pytest.approx(0.85)
    model = SpeedModel(p, events)
    # 事件开始前，预测看不到这段浮动。
    hidden = model.with_knowledge(event.t_start_s - 1)
    arc = event.arc_ids[0]
    t_mid = (event.t_start_s + event.t_end_s) / 2
    assert hidden.speed_mps("arterial", t_mid, arc) == pytest.approx(hidden.planning_mps("arterial", t_mid))
    visible = model.with_knowledge(event.t_start_s)
    assert visible.speed_mps("arterial", t_mid, arc) == pytest.approx(
        visible.planning_mps("arterial", t_mid) * event.multiplier
    )
    # 真实轨迹从一开始就使用实现表。
    truth = model.with_knowledge(None)
    assert truth.speed_mps("branch", t_mid, arc) == pytest.approx(
        truth.planning_mps("branch", t_mid) * event.multiplier
    )
    # 8:00 的规划速度：主干 12*0.70=8.4 m/s，支路 8*0.70=5.6 m/s。
    assert model.planning_mps("arterial", 0) == pytest.approx(8.4)
    assert model.planning_mps("branch", 0) == pytest.approx(5.6)
    assert model.planning_mps("arterial", 3600) == pytest.approx(12 * 0.85)
    assert model.planning_mps("arterial", 7200) == pytest.approx(12.0)


def test_event_sensitivity_amplitudes():
    p = load_params()
    for amp in (0.05, 0.15, 0.25):
        event = build_events([(1, 2, 3, 4)], seed=4, p=p, amplitude=amp)[0]
        assert abs(event.multiplier - 1.0) == pytest.approx(amp)


def test_adjacent_event_group_changes_igp_only_on_those_arcs():
    p = load_params()
    event = SpeedEvent((7, 8, 9), 0.0, 1200.0, 1.15)
    model = SpeedModel(p, (event,), knowledge_time=0.0)
    assert model.speed_mps("arterial", 10, 7) == pytest.approx(8.4 * 1.15)
    assert model.speed_mps("arterial", 10, 99) == pytest.approx(8.4)
