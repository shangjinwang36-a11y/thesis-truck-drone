"""确定稿对齐：时限墙、在线约束、多客户航次。"""

from __future__ import annotations

import random
import time
from copy import deepcopy

import pytest

from td_synhgs.construct import _append_at, _peel_sorties, _try_append_customer, build_plan
from td_synhgs.deadline import DeadlineExceeded, check_deadline
from td_synhgs.hgs import td_synhgs
from td_synhgs.network import Arc, Network
from td_synhgs.online import (
    _alns_move,
    _command_still_open,
    _split_remaining,
    beam_search,
    infer_affected,
    wait_only,
)
from td_synhgs.params import load_params
from td_synhgs.plan import Customer, Plan, Sortie, Stop, TruckRoute, World
from td_synhgs.routing import first_fork_arrival, shortest_path
from td_synhgs.simulate import SimResult, StopTrace, simulate
from td_synhgs.solomon import compute_mass_scale
from td_synhgs.speeds import SpeedModel


def _line_world():
    p = load_params()
    arcs = {
        0: Arc(0, 0, 1, 10000, "arterial", 0, 0, 10000, 0, "H"),
        1: Arc(1, 1, 2, 10000, "arterial", 10000, 0, 20000, 0, "H"),
        2: Arc(2, 2, 1, 10000, "arterial", 20000, 0, 10000, 0, "H"),
        3: Arc(3, 1, 0, 10000, "arterial", 10000, 0, 0, 0, "H"),
        4: Arc(4, 1, 3, 10000, "arterial", 10000, 0, 10000, 10000, "H"),
        5: Arc(5, 3, 1, 10000, "arterial", 10000, 10000, 10000, 0, "H"),
    }
    turns = {}
    outgoing = {0: [0], 1: [1, 3, 4], 2: [2], 3: [5]}
    incoming = {1: [0, 5], 2: [1], 0: [3], 3: [4]}
    for tail_arcs in outgoing.values():
        for a in tail_arcs:
            for b in outgoing.get(arcs[a].head, []):
                turns[(a, b)] = True
    net = Network(
        synthetic=True,
        nodes={0: (0.0, 0.0), 1: (10000.0, 0.0), 2: (20000.0, 0.0), 3: (10000.0, 10000.0)},
        arcs=arcs,
        outgoing=outgoing,
        incoming=incoming,
        turn_allowed=turns,
        turn_kind={k: "left" for k in turns},
        access={},
        corridors=[(0, 1), (0, 4)],
    )
    scale = compute_mass_scale()
    customers = {
        1: Customer(1, 10000.0, 0.0, 10, 1.0, 1),
        2: Customer(2, 20000.0, 0.0, 10, 1.2, 2),
        3: Customer(3, 10000.0, 10000.0, 10, 1.0, 3),
    }
    return World(p, net, "LINE3", 2, customers, 0, (0.0, 0.0), 2, 4, scale)


def _two_truck_plan(world: World) -> Plan:
    return Plan(
        "TD-SynHGS",
        "LINE3",
        2,
        [
            TruckRoute(0, [Stop(1, True), Stop(2, True)], [Sortie(0, [2], 1, 1, 5000.0, 1)]),
            TruckRoute(1, [Stop(3, True)], []),
        ],
    )


def test_offline_and_routing_abort_at_deadline():
    world = _line_world()
    with pytest.raises(DeadlineExceeded):
        check_deadline(time.perf_counter() - 1.0)
    started = time.perf_counter()
    with pytest.raises(DeadlineExceeded):
        shortest_path(world.network, 0, 2, 0.0, SpeedModel(world.params), deadline=started - 0.01)
    started = time.perf_counter()
    ind = td_synhgs(world, 0.15, seed=2)
    elapsed = time.perf_counter() - started
    assert ind is not None
    assert elapsed < 1.5
    assert hasattr(ind, "result")


def test_wait_only_obeys_budget():
    world = _line_world()
    # 两个不可行等待候选也必须在预算内返回。
    plan = Plan(
        "TD-SynHGS",
        "LINE3",
        2,
        [TruckRoute(0, [Stop(1, True), Stop(2, True), Stop(3, True)], [])],
    )
    events = ()
    started = time.perf_counter()
    instr = wait_only(plan, world, events, 0.0, 0.08)
    elapsed = time.perf_counter() - started
    assert elapsed < 1.0
    assert instr.method == "仅原站等待"


def test_infer_affected_uses_violations_not_first_sortie_truck():
    world = _line_world()
    plan = _two_truck_plan(world)
    traces = [
        StopTrace(0, None, "depot_out", 0, 10, 130, 0),
        StopTrace(0, 1, "customer", 20, 80, 200, 100),
        StopTrace(1, 3, "customer", 20, 80, 200, 100, energy_margin_kwh=0.001),
        StopTrace(1, None, "depot_in", 200, 200, 200, 100),
    ]
    result = SimResult(
        False,
        ["energy_reserve"],
        1.0,
        1.0,
        1.0,
        1.0,
        0.0,
        200.0,
        0.1,
        traces,
        [200.0],
        [],
        {0: [], 1: ["energy_reserve"]},
    )
    ids, critical = infer_affected(result, world, reasons=["energy"])
    assert ids == [1]
    assert any(item[0] == 1 for item in critical)


def test_dispatch_gate_closes_after_latest_command_time():
    traces = [
        StopTrace(0, 1, "customer", 20, 80, 200, latest_command_s=50.0),
    ]
    result = SimResult(True, [], 1, 1, 1, 1, 0, 80, 0, traces, [80], [], {})
    assert _command_still_open(result, 40.0, [(0, 1, "customer")], [0]) is True
    assert _command_still_open(result, 50.0, [(0, 1, "customer")], [0]) is True
    assert _command_still_open(result, 51.0, [(0, 1, "customer")], [0]) is False
    # 旧实现 any(departure>=t_now) 在 51 秒仍为真（80>=51），新实现必须关上。
    assert traces[0].departure_s >= 51.0


def test_fast_alns_move_stays_on_the_same_truck():
    world = _line_world()
    plan = _two_truck_plan(world)
    result = simulate(plan, world, SpeedModel(world.params))
    owners = {cid: truck.truck_id for truck in plan.trucks for cid in truck.assigned_customers()}
    import random

    rng = random.Random(0)
    for _ in range(20):
        moved = _alns_move(plan, world, rng, 0.0, result)
        after = {cid: truck.truck_id for truck in moved.trucks for cid in truck.assigned_customers()}
        assert after == owners
        assert set(moved.all_customers()) == set(plan.all_customers())
        # 不得把全部航次抹成纯地送。
        assert any(truck.sorties for truck in moved.trucks) or any(truck.sorties for truck in plan.trucks) is False


def test_beam_does_not_reassign_already_launched_drone_customers():
    world = _line_world()
    plan = Plan(
        "TD-SynHGS",
        "LINE3",
        2,
        [
            TruckRoute(
                0,
                [Stop(1, True), Stop(3, True)],
                [Sortie(0, [2], 1, 1, 5000.0, 1)],
            )
        ],
    )
    # 人工基线：航次已在 t=100 放飞，当前时刻 500。
    base = simulate(plan, world, SpeedModel(world.params))
    # 不论仿真是否找到放飞弧，都注入一条已发生的放飞记录来检验拆分逻辑。
    base.launches = [{"truck_id": 0, "drone_slot": 0, "t_sep": 100.0, "arc": 1, "mileage": 5000.0, "customers": [2]}]
    fixed, pending, kept = _split_remaining(plan.trucks[0], base, 500.0)
    assert 2 not in pending
    assert kept
    assert all(2 in s.customers for s in kept)
    # 束搜索不得改写已经发生的放飞。
    instr = beam_search(plan, world, (), 500.0, 0.2, 4, affected_ids=[0])
    if instr.result is not None and instr.plan is not plan:
        from td_synhgs.online import _rewrote_past_launch

        launch_map = {(item["truck_id"], tuple(item["customers"])): (item["arc"], item["mileage"]) for item in base.launches}
        assert not _rewrote_past_launch(instr.result, launch_map, 500.0)


def test_search_can_build_a_feasible_two_customer_sortie():
    """搜索算子必须能构造出可行的两客户航次（载荷合计 ≤ 4 kg，接机仍在本车客户点）。"""
    from td_synhgs.network import Arc, Network
    from td_synhgs.params import load_params
    from td_synhgs.solomon import compute_mass_scale

    p = load_params()
    arcs = {
        0: Arc(0, 0, 1, 10000, "arterial", 0, 0, 10000, 0, "H"),
        1: Arc(1, 1, 0, 10000, "arterial", 10000, 0, 0, 0, "H"),
    }
    net = Network(
        True,
        {0: (0.0, 0.0), 1: (10000.0, 0.0)},
        arcs,
        {0: [0], 1: [1]},
        {1: [0], 0: [1]},
        {},
        {},
        {},
        [(0,), (1,)],
    )
    world = World(
        p,
        net,
        "LINE",
        2,
        {
            1: Customer(1, 8000.0, 500.0, 10, 1.0, 1),
            2: Customer(2, 10000.0, 0.0, 10, 1.5, 1),
        },
        0,
        (0.0, 0.0),
        1,
        2,
        compute_mass_scale(),
    )
    plan = Plan(
        "TD-SynHGS",
        "LINE",
        2,
        [TruckRoute(0, [Stop(2, True)], [Sortie(0, [1], 0, 0, 5000.0, 0)])],
    )
    import random

    appended = _try_append_customer(plan, plan.trucks[0], world, random.Random(0), SpeedModel(world.params))
    assert appended is not None, "并入算子应当能把第二名客户写进已有航次"
    two = [s for t in appended.trucks for s in t.sorties if len(s.customers) >= 2]
    assert two, "搜索应当构造出两客户航次，而不是只在仿真里允许"
    assert set(two[0].customers) == {1, 2}
    assert sum(world.mass(c) for c in two[0].customers) <= world.params.drone_kg
    # 接机点仍是本车停靠的客户 2；若他同时是投递点，则不再地面重复交付。
    rec = appended.trucks[0].stops[two[0].recovery_index]
    assert rec.customer_id == 2
    assert rec.ground is False
    result = simulate(appended, world, SpeedModel(world.params))
    assert result.feasible, result.violations


def test_first_fork_command_time_is_not_previous_departure():
    world = _line_world()
    speed = SpeedModel(world.params)
    path = shortest_path(world.network, 0, 2, 0.0, speed)
    assert path.ok
    when, reason = first_fork_arrival(world.network, path, 0.0, speed)
    assert reason in {"origin_fork", "fork", "fallback_next_arrival"}
    # 仓库出发：节点 0 只有一条出弧，第一个叉口应在节点 1（三条出路）。
    if reason == "fork":
        assert when > 0.0


def test_append_still_finds_host_after_removing_an_earlier_stop():
    """删掉接机点之前的地送停靠后，并入算子仍应认到宿主航次。"""
    world = _line_world()
    # 停靠 2、3；航次先送客户 1，在客户 3 接机。再把客户 2 并入该航次。
    plan = Plan(
        "TD-SynHGS",
        "LINE3",
        2,
        [TruckRoute(0, [Stop(2, True), Stop(3, True)], [Sortie(0, [1], 1, 1, 5000.0, 1)])],
    )
    host = plan.trucks[0].sorties[0]
    appended = _append_at(plan, plan.trucks[0], 0, host, world, SpeedModel(world.params))
    assert appended is not None
    two = [s for t in appended.trucks for s in t.sorties if 2 in s.customers]
    assert two and 1 in two[0].customers and 2 in two[0].customers
    rec = appended.trucks[0].stops[two[0].recovery_index]
    assert rec.customer_id == 3


def test_equal_cost_keeps_the_sortie_plan():
    """成本实质相同时保留空运更多的可行方案；更贵的航次方案不接受。"""
    from td_synhgs.construct import _prefer

    class Score:
        def __init__(self, cost: float):
            self.feasible = True
            self.cost = cost

    ground = Plan("TD-SynHGS", "LINE3", 2, [TruckRoute(0, [Stop(1, True), Stop(2, True)], [])])
    flown = Plan(
        "TD-SynHGS",
        "LINE3",
        2,
        [TruckRoute(0, [Stop(2, True)], [Sortie(0, [1], 0, 0, 10.0, 0)])],
    )
    assert _prefer(Score(10.0), flown, Score(10.0), ground)
    assert _prefer(Score(10.0), ground, Score(10.0), flown) is False
    assert _prefer(Score(10.2), flown, Score(10.0), ground) is False
    assert _prefer(Score(9.0), flown, Score(10.0), ground)


def test_over_payload_and_cross_truck_sorties_are_rejected():
    world = _line_world()
    heavy = world.customers[1]
    world.customers[1] = type(heavy)(heavy.ident, heavy.x, heavy.y, heavy.demand, 5.0, heavy.node)
    plan = Plan(
        "TD-SynHGS",
        "LINE3",
        2,
        [TruckRoute(0, [Stop(2, True)], [Sortie(0, [1], 0, 0, 5000.0, 0)])],
    )
    result = simulate(plan, world, SpeedModel(world.params))
    assert result.feasible is False
    assert "drone_payload" in result.violation_set()

    world = _line_world()
    shared = _two_truck_plan(world)
    shared.trucks[0].sorties[0] = Sortie(0, [2, 3], 1, 1, 5000.0, 1)
    result = simulate(shared, world, SpeedModel(world.params))
    assert result.feasible is False
    assert "cross_truck" in result.violation_set()


def test_construction_uses_drones_when_legal_on_c101_50():
    """50 客户实例上，合法强化后的初始解不应几乎全是卡车送完。"""
    from td_synhgs.construct import aerial_count, intensify_sorties
    from td_synhgs.network import build_network
    from td_synhgs.params import load_params
    from td_synhgs.plan import world_from_instance
    from td_synhgs.solomon import compute_mass_scale, load_instance

    params = load_params()
    instance = load_instance("C101-50")
    network = build_network(instance, params, seed=2)
    world = world_from_instance(instance, network, compute_mass_scale(params), params, 2)
    plan = build_plan(world, "TD-SynHGS", random.Random(2), peel=True)
    result = simulate(plan, world, SpeedModel(world.params))
    assert result.feasible, result.violations
    assert aerial_count(plan) >= 6
    for truck in plan.trucks:
        for sortie in truck.sorties:
            assert 0 <= sortie.recovery_index < len(truck.stops)
            assert truck.stops[sortie.recovery_index].customer_id in world.customers
            assert sum(world.mass(c) for c in sortie.customers) <= world.params.drone_kg + 1e-9
    # 纯地送再强化，也应能合法地增加空运而不是卡在 0–2 单。
    truck_only = build_plan(world, "TD-SynHGS", random.Random(2), peel=False)
    boosted = intensify_sorties(truck_only, world, random.Random(2), max_evals=80)
    boosted_result = simulate(boosted, world, SpeedModel(world.params))
    assert boosted_result.feasible, boosted_result.violations
    assert aerial_count(boosted) >= 6
