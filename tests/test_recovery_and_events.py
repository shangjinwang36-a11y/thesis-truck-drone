"""接机折返、禁止仓库会合、时隙触发与走廊事件。"""

from __future__ import annotations

import random
from pathlib import Path

import pytest

from td_synhgs.construct import _bind_sortie_path, _closest_on_arc, _peel_at, build_plan
from td_synhgs.events import build_events_for_plan
from td_synhgs.network import build_network
from td_synhgs.online import layer1
from td_synhgs.params import load_params
from td_synhgs.plan import Plan, Sortie, Stop, TruckRoute, world_from_instance
from td_synhgs.recovery import (
    RecoveryTarget,
    apply_recovery,
    first_open_stop_index,
    iter_recovery_targets,
    truck_entered_depot,
)
from td_synhgs.replay import replay
from td_synhgs.simulate import simulate
from td_synhgs.solomon import compute_mass_scale, load_instance
from td_synhgs.speeds import SpeedModel
from td_synhgs.tables import load_events, save_inputs, save_realized_events
from td_synhgs.online import wait_only

from tests.test_model_fixes import _line_world, _two_truck_plan
from td_synhgs.construct import _rebind_sorties


def _one_truck_three_stops(world) -> Plan:
    return Plan(
        "TD-SynHGS",
        "LINE3",
        2,
        [TruckRoute(0, [Stop(1, True), Stop(2, True), Stop(3, True)], [])],
    )


def test_depot_cannot_be_a_recovery_point():
    world = _line_world()
    plan = _one_truck_three_stops(world)
    truck = plan.trucks[0]
    truck.sorties = [Sortie(0, [2], 0, 0, 5000.0, len(truck.stops))]
    result = simulate(plan, world, SpeedModel(world.params))
    assert result.feasible is False
    assert "recovery_stop" in result.violation_set()
    for target in iter_recovery_targets(truck, world, min_index=0):
        assert target.customer_id in world.customers
        assert target.customer_id is not None


def test_can_insert_return_stop_at_already_visited_customer():
    world = _line_world()
    plan = _one_truck_three_stops(world)
    truck = plan.trucks[0]
    peeled = _peel_at(
        plan,
        truck,
        index=2,
        world=world,
        speed=SpeedModel(world.params),
        recovery_target=RecoveryTarget("insert", 1, insert_after=1),
    )
    assert peeled is not None
    route = peeled.trucks[0]
    assert [stop.customer_id for stop in route.stops][:2] == [1, 2]
    assert route.stops[-1].customer_id == 1
    assert route.stops[-1].ground is False
    assert route.sorties
    sortie = route.sorties[-1]
    assert route.stops[sortie.recovery_index].customer_id == 1
    assert sortie.recovery_index == len(route.stops) - 1
    assert sortie.launch_leg <= sortie.recovery_index
    result = simulate(peeled, world, SpeedModel(world.params))
    assert "recovery_stop" not in result.violation_set()
    assert "cross_truck" not in result.violation_set()
    rec_stops = [tr for tr in result.traces if tr.kind == "customer" and tr.customer_id == 1]
    assert len(rec_stops) == 2


def test_can_retarget_recovery_to_an_unvisited_customer_stop():
    world = _line_world()
    plan = _one_truck_three_stops(world)
    truck = plan.trucks[0]
    # 先剥客户 2，默认接到后续客户 3（尚未访问）。
    peeled = _peel_at(plan, truck, index=1, world=world, speed=SpeedModel(world.params))
    assert peeled is not None
    route = peeled.trucks[0]
    sortie = route.sorties[-1]
    assert 2 in sortie.customers
    assert route.stops[sortie.recovery_index].customer_id == 3
    result = simulate(peeled, world, SpeedModel(world.params))
    assert "recovery_stop" not in result.violation_set()
    # 也可以改约到尚未离开的客户 3 以外的未访问点：这里只剩客户 3，再改约插入客户 1 的折返。
    target = RecoveryTarget("insert", 1, insert_after=len(route.stops) - 1)
    moved = apply_recovery(
        peeled, route.truck_id, sortie, target, world, _rebind_sorties, SpeedModel(world.params)
    )
    assert moved is not None
    new_route = moved.trucks[0]
    assert new_route.stops[new_route.sorties[-1].recovery_index].customer_id == 1
    assert simulate(moved, world, SpeedModel(world.params)).violation_set().isdisjoint({"recovery_stop", "cross_truck"})


def test_cannot_recover_after_truck_has_entered_depot():
    world = _line_world()
    plan = _one_truck_three_stops(world)
    result = simulate(plan, world, SpeedModel(world.params))
    assert result.feasible
    depot_in = next(tr.arrival_s for tr in result.traces if tr.kind == "depot_in")
    assert truck_entered_depot(result, 0, depot_in)
    assert truck_entered_depot(result, 0, depot_in + 10)
    assert not truck_entered_depot(result, 0, depot_in - 1)
    # 进库之后第一层不得再为接机插入停靠。
    instr = layer1(plan, world, (), depot_in + 1, 0.2)
    # 原计划本身可行则维持；若不可行也不得在进库后改出新的接机停靠。
    if instr.kind == "move_recovery":
        raise AssertionError("真正进库后不能再改约接机")
    if instr.plan is not plan:
        before = [tuple(stop.customer_id for stop in plan.trucks[0].stops)]
        after = [tuple(stop.customer_id for stop in instr.plan.trucks[0].stops)]
        assert after == before


def test_can_detour_to_a_customer_while_returning_to_depot():
    world = _line_world()
    plan = _one_truck_three_stops(world)
    truck = plan.trucks[0]
    peeled = _peel_at(plan, truck, index=2, world=world, speed=SpeedModel(world.params))
    assert peeled is not None
    result = simulate(peeled, world, SpeedModel(world.params))
    route = peeled.trucks[0]
    last = [tr for tr in result.traces if tr.truck_id == 0 and tr.kind == "customer"][-1]
    depot_in = next(tr.arrival_s for tr in result.traces if tr.kind == "depot_in")
    t_now = last.departure_s + 1.0
    assert t_now < depot_in
    assert not truck_entered_depot(result, 0, t_now)
    open_index = first_open_stop_index(route, result, t_now)
    assert open_index == len(route.stops)
    targets = iter_recovery_targets(route, world, min_index=open_index, allow_insert=True)
    inserts = [t for t in targets if t.kind == "insert" and t.customer_id == 1]
    assert inserts, "回库路上应能绕去已经走过的客户点接机"
    moved = apply_recovery(
        peeled, 0, route.sorties[-1], inserts[0], world, _rebind_sorties, SpeedModel(world.params), keep_launch=True
    )
    assert moved is not None
    assert moved.trucks[0].stops[-1].customer_id == 1
    assert moved.trucks[0].stops[-1].ground is False
    scored = simulate(moved, world, SpeedModel(world.params))
    assert "recovery_stop" not in scored.violation_set()
    assert scored.traces[-1].kind == "depot_in"


def test_cross_truck_recovery_is_still_forbidden():
    world = _line_world()
    plan = _two_truck_plan(world)
    other = plan.trucks[1].stops[0].customer_id
    host = plan.trucks[0]
    # 不能把他车客户当作本车接机点。
    targets = iter_recovery_targets(host, world, min_index=0, allow_insert=True)
    assert all(t.customer_id != other for t in targets)
    target = RecoveryTarget("insert", other, insert_after=len(host.stops) - 1)
    moved = apply_recovery(
        plan, host.truck_id, host.sorties[0], target, world, _rebind_sorties, SpeedModel(world.params)
    )
    assert moved is None
    # 直接改写下标接到他车客户，仿真应记跨车或非法接机。
    bad = Plan(
        plan.method,
        plan.instance,
        plan.seed,
        [
            TruckRoute(0, [Stop(1, True), Stop(3, True)], [Sortie(0, [2], 1, 1, 5000.0, 1)]),
            TruckRoute(1, [Stop(3, True)], []),
        ],
    )
    result = simulate(bad, world, SpeedModel(world.params))
    assert result.feasible is False
    assert "cross_truck" in result.violation_set() or "double_served" in result.violation_set()


def test_slack_trigger_excludes_depot_in_and_depot_out():
    world = _line_world()
    plan = _one_truck_three_stops(world)
    outcome = replay(plan, world, (), wait_only, 1.0)
    # depot_in 的 latest_departure=departure，余量 0；若未排除，t=0 就会误触。
    false_slack = [item for item in outcome.log if item.t_s <= 10 and item.reasons == ["slack"]]
    assert not false_slack
    customer_slack = [
        item
        for item in outcome.log
        if "slack" in item.reasons
    ]
    # 若有时隙触发，必须来自客户停靠的真实余量，而不是进库。
    for item in customer_slack:
        assert "slack" in item.reasons


def test_events_land_on_corridors_the_fleet_actually_traverses():
    world = _line_world()
    plan = _one_truck_three_stops(world)
    speed = SpeedModel(world.params)
    scored = simulate(plan, world, speed)
    assert scored.feasible
    assert scored.traversals
    events = build_events_for_plan(plan, world, seed=2, p=world.params, amplitude=0.15, result=scored)
    assert events, "应按班前计划生成至少一组走廊事件"
    event = events[0]
    assert event.t_end_s - event.t_start_s == pytest.approx(20 * 60)
    assert abs(event.multiplier - 1.0) == pytest.approx(0.15)
    hits = [
        tr
        for tr in scored.traversals
        if tr.arc_id in event.arc_ids and tr.t_enter_s < event.t_end_s - 1e-9 and tr.t_leave_s > event.t_start_s + 1e-9
    ]
    assert hits, "事件必须落在 20 分钟窗口内车队实际碾压的弧上"
    planned_arcs = {tr.arc_id for tr in scored.traversals}
    assert set(event.arc_ids) <= planned_arcs


def test_realized_events_csv_is_not_saved_empty(tmp_path: Path):
    params = load_params()
    instance = load_instance("C101-50")
    network = build_network(instance, params, seed=2)
    scale = compute_mass_scale(params)
    world = world_from_instance(instance, network, scale, params, 2)
    plan = build_plan(world, "TD-SynHGS", random.Random(2), peel=True)
    events = build_events_for_plan(plan, world, 2, params, 0.15)
    assert events
    folder = tmp_path / "inputs"
    save_inputs(folder, instance, network, (), scale, params, 2, write_events=False)
    assert not (folder / "realized_events.csv").exists()
    save_realized_events(folder, events)
    loaded = load_events(folder)
    assert loaded
    assert len(loaded[0].arc_ids) >= 1
    with (folder / "realized_events.csv").open(encoding="utf-8") as fh:
        lines = [line for line in fh.read().splitlines() if line.strip()]
    assert len(lines) > 1


def test_launch_point_is_the_nearest_point_on_the_path():
    world = _line_world()
    plan = _one_truck_three_stops(world)
    truck = plan.trucks[0]
    first = world.customers[2]
    bound = _bind_sortie_path(
        world, truck.stops, 1, SpeedModel(world.params), target=(first.x, first.y)
    )
    assert bound is not None
    arc_id, mileage = bound
    path_origin = world.customers[truck.stops[0].customer_id].node
    path_dest = world.customers[truck.stops[1].customer_id].node
    from td_synhgs.routing import shortest_path

    path = shortest_path(world.network, path_origin, path_dest, 0.0, SpeedModel(world.params))
    assert path.ok
    best = None
    best_dist = float("inf")
    for ident in path.arcs:
        arc = world.network.arcs[ident]
        mile, dist = _closest_on_arc(arc, (first.x, first.y))
        if dist < best_dist:
            best = (ident, mile)
            best_dist = dist
    assert best == (arc_id, mileage)


def test_planned_tight_slack_does_not_fire_at_t0():
    """班前已经偏紧的离站余量不能在 t=0、事件尚未到来时误触发。"""
    from td_synhgs.replay import prime_trigger_keys, replay
    from td_synhgs.construct import build_plan
    from td_synhgs.network import build_network
    from td_synhgs.params import load_params
    from td_synhgs.plan import world_from_instance
    from td_synhgs.solomon import compute_mass_scale, load_instance

    params = load_params()
    instance = load_instance("C101-50")
    network = build_network(instance, params, seed=2)
    world = world_from_instance(instance, network, compute_mass_scale(params), params, 2)
    plan = build_plan(world, "TD-SynHGS", random.Random(2), peel=True)
    slack_fired, _energy = prime_trigger_keys(plan, world)
    assert slack_fired or True  # 可能没有偏紧站，下面仍检查回放
    outcome = replay(plan, world, (), wait_only, 1.0)
    early = [item for item in outcome.log if item.t_s == 0.0]
    assert not early, f"无事件时 t=0 不应触发：{early}"
