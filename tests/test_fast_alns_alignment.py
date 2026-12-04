"""快速 ALNS 与本文在线方法对齐：何时改、途中能做什么、预算内如何接受。"""

from __future__ import annotations

import random

import pytest

from td_synhgs.deadline import DeadlineExceeded
from td_synhgs.margins import assess_safety
from td_synhgs.network import Arc, Network
from td_synhgs.online import (
    _alns_move,
    _alns_wait,
    _rank,
    fast_alns,
    paper_policy,
    wait_only,
)
from td_synhgs.params import load_params
from td_synhgs.plan import Customer, Plan, Sortie, Stop, TruckRoute, World
from td_synhgs.replay import replay
from td_synhgs.simulate import SimResult, StopTrace, simulate
from td_synhgs.solomon import compute_mass_scale
from td_synhgs.speeds import SpeedEvent, SpeedModel


def _world(second_truck: bool = False):
    params = load_params()
    arcs = {
        0: Arc(0, 0, 1, 2000, "arterial", 0, 0, 2000, 0, "H"),
        1: Arc(1, 1, 2, 2000, "arterial", 2000, 0, 4000, 0, "H"),
        2: Arc(2, 2, 1, 2000, "arterial", 4000, 0, 2000, 0, "H"),
        3: Arc(3, 1, 0, 2000, "arterial", 2000, 0, 0, 0, "H"),
    }
    turns = {}
    outgoing = {0: [0], 1: [1, 3], 2: [2]}
    incoming = {1: [0], 2: [1], 0: [3]}
    for tails in outgoing.values():
        for arc_id in tails:
            for nxt in outgoing.get(arcs[arc_id].head, []):
                turns[(arc_id, nxt)] = True
    network = Network(
        True,
        {0: (0.0, 0.0), 1: (2000.0, 0.0), 2: (4000.0, 0.0)},
        arcs,
        outgoing,
        incoming,
        turns,
        {key: "left" for key in turns},
        {},
        [(0, 1)],
    )
    customers = {
        1: Customer(1, 2000.0, 0.0, 10, 1.0, 1),
        2: Customer(2, 4000.0, 0.0, 10, 1.0, 2),
        3: Customer(3, 1000.0, 4500.0, 10, 1.0, 1),
    }
    if second_truck:
        customers[4] = Customer(4, 4000.0, 0.0, 10, 1.0, 2)
    return World(
        params,
        network,
        "WAIT",
        4,
        customers,
        0,
        (0.0, 0.0),
        2 if second_truck else 1,
        4,
        compute_mass_scale(),
    )


def _window_plan() -> Plan:
    """卡车先到接机点，无人机还在飞，窗口不够；原站短等待可以修好。"""
    return Plan(
        "TD-SynHGS",
        "WAIT",
        4,
        [TruckRoute(0, [Stop(1, True), Stop(2, True)], [Sortie(0, [3], 0, 0, 200.0, 1)])],
    )


def _safe_plan() -> Plan:
    return Plan(
        "TD-SynHGS",
        "WAIT",
        4,
        [TruckRoute(0, [Stop(1, True), Stop(2, True), Stop(3, True)], [])],
    )


def _owners(plan: Plan) -> dict[int, int]:
    return {cid: truck.truck_id for truck in plan.trucks for cid in truck.assigned_customers()}


def _fake_result(feasible: bool, cost: float) -> SimResult:
    window = [{"U": 80.0, "r": 20.0, "sigma": 30.0}] if feasible else [{"U": 0.0, "r": 20.0, "sigma": 30.0}]
    trace = StopTrace(0, 1, "customer", 10.0, 40.0, 80.0, 0.0, window, 0.2 if feasible else -0.1, 0)
    return SimResult(
        feasible,
        [] if feasible else ["window"],
        cost,
        cost,
        1.0,
        1.0,
        0.0,
        40.0,
        0.1,
        [trace],
        [40.0],
    )


def test_visible_event_still_safe_fast_alns_maintains_and_matches_cost():
    world = _world()
    plan = _safe_plan()
    events = (SpeedEvent((0,), 0.0, 1200.0, 1.05),)
    shocked = simulate(plan, world, SpeedModel(world.params, events, 0.0))
    status = assess_safety(shocked, 0.0)
    assert shocked.feasible and not status.needs_repair
    assert status.min_window_margin_s >= 0.0

    paper = paper_policy(plan, world, events, 0.0, 1.0)
    waited = wait_only(plan, world, events, 0.0, 1.0)
    alns = fast_alns(plan, world, events, 0.0, 1.0, seed=4)
    assert alns.kind == "maintain"
    assert alns.plan is plan
    assert alns.elapsed_s < 0.2
    assert alns.result is not None and alns.result.feasible
    assert alns.result.cost == pytest.approx(paper.result.cost)
    assert alns.result.cost == pytest.approx(waited.result.cost)

    reviewed = replay(plan, world, events, fast_alns, 1.0, seed=4)
    paper_replay = replay(plan, world, events, paper_policy, 1.0)
    wait_replay = replay(plan, world, events, wait_only, 1.0)
    assert reviewed.log and all(item.instruction == "maintain" for item in reviewed.log)
    assert reviewed.plan is plan
    assert reviewed.final.cost == pytest.approx(paper_replay.final.cost)
    assert reviewed.final.cost == pytest.approx(wait_replay.final.cost)


def test_fast_alns_can_wait_and_can_repair_a_wait_only_case():
    world = _world()
    plan = _window_plan()
    base = simulate(plan, world, SpeedModel(world.params))
    assert not base.feasible and assess_safety(base).needs_repair
    waited = _alns_wait(plan, world, random.Random(0), 0.0, base, (), SpeedModel(world.params), None, None)
    assert waited is not None
    assert waited.trucks[0].waits
    assert not any(truck.waits for truck in plan.trucks)

    wait = wait_only(plan, world, (), 0.0, 1.0)
    assert wait.kind == "wait_only" and wait.result.feasible
    assert not assess_safety(wait.result).needs_repair

    alns = fast_alns(plan, world, (), 0.0, 0.6, seed=4)
    assert alns.kind == "fast_alns"
    assert alns.result is not None and alns.result.feasible
    assert not assess_safety(alns.result).needs_repair
    assert _rank(alns.result, alns.plan) <= _rank(wait.result, wait.plan)
    assert alns.elapsed_s >= 0.45
    assert _owners(alns.plan) == _owners(plan)
    assert set(alns.plan.all_customers()) == set(plan.all_customers())


def test_fast_alns_keeps_the_better_incumbent_not_the_first_feasible(monkeypatch):
    world = _world()
    origin = _window_plan()
    origin._tag = "bad"
    worse = _window_plan()
    worse._tag = "worse"
    better = _window_plan()
    better._tag = "better"
    sequence = [worse, better]

    def fake_move(plan, *args, **kwargs):
        del plan, args, kwargs
        sequence.append(sequence.pop(0))
        return sequence[-1]

    def fake_simulate(plan, *args, **kwargs):
        del args, kwargs
        tag = getattr(plan, "_tag", "bad")
        if tag == "better":
            return _fake_result(True, 10.0)
        if tag == "worse":
            return _fake_result(True, 50.0)
        return _fake_result(False, 1_000_000.0)

    monkeypatch.setattr("td_synhgs.online._alns_move", fake_move)
    monkeypatch.setattr("td_synhgs.online.simulate", fake_simulate)
    instr = fast_alns(origin, world, (), 0.0, 0.35, seed=4)
    assert instr.kind == "fast_alns"
    assert instr.result is not None and instr.result.feasible
    assert instr.result.cost == pytest.approx(10.0)
    assert instr.plan is better
    assert instr.elapsed_s >= 0.25


def test_equal_cost_keeps_the_plan_with_more_aerial_customers(monkeypatch):
    world = _world()
    origin = _window_plan()
    origin._tag = "bad"
    fewer = Plan("TD-SynHGS", "WAIT", 4, [TruckRoute(0, [Stop(1, True), Stop(2, True), Stop(3, True)], [])])
    fewer._tag = "tie"
    more = _window_plan()
    more._tag = "tie"
    sequence = [fewer, more]

    def fake_move(plan, *args, **kwargs):
        del plan, args, kwargs
        sequence.append(sequence.pop(0))
        return sequence[-1]

    def fake_simulate(plan, *args, **kwargs):
        del args, kwargs
        if getattr(plan, "_tag", "bad") == "tie":
            return _fake_result(True, 10.0)
        return _fake_result(False, 1_000_000.0)

    monkeypatch.setattr("td_synhgs.online._alns_move", fake_move)
    monkeypatch.setattr("td_synhgs.online.simulate", fake_simulate)
    instr = fast_alns(origin, world, (), 0.0, 0.35, seed=4)
    assert instr.plan is more
    assert instr.result is not None and instr.result.cost == pytest.approx(10.0)
    assert _rank(instr.result, instr.plan) < _rank(instr.result, fewer)


def test_timeout_returns_the_feasible_incumbent(monkeypatch):
    world = _world()
    origin = _window_plan()
    origin._tag = "bad"
    found = _window_plan()
    found._tag = "found"
    state = {"n": 0}

    def fake_move(plan, *args, **kwargs):
        del plan, args, kwargs
        return found

    def fake_simulate(plan, *args, **kwargs):
        del args, kwargs
        if getattr(plan, "_tag", "") == "found":
            return _fake_result(True, 12.0)
        return _fake_result(False, 1_000_000.0)

    def expire(deadline):
        state["n"] += 1
        if state["n"] >= 2:
            raise DeadlineExceeded()

    monkeypatch.setattr("td_synhgs.online._alns_move", fake_move)
    monkeypatch.setattr("td_synhgs.online.simulate", fake_simulate)
    monkeypatch.setattr("td_synhgs.online.check_deadline", expire)
    instr = fast_alns(origin, world, (), 0.0, 1.0, seed=4)
    assert instr.kind == "fast_alns"
    assert instr.result is not None and instr.result.feasible
    assert instr.result.cost == pytest.approx(12.0)


def test_timeout_without_a_feasible_neighbor_does_not_drop_the_base_result(monkeypatch):
    world = _world()
    origin = _window_plan()

    def same_plan(plan, *args, **kwargs):
        del args, kwargs
        return plan

    monkeypatch.setattr("td_synhgs.online._alns_move", same_plan)
    instr = fast_alns(origin, world, (), 0.0, 0.2, seed=4)
    assert instr.kind == "infeasible"
    assert instr.result is not None
    assert instr.result.feasible is False


def test_midshift_hard_constraints_hold_for_the_new_neighborhood():
    world = _world(second_truck=True)
    plan = Plan(
        "TD-SynHGS",
        "WAIT",
        4,
        [
            TruckRoute(
                0,
                [Stop(1, True)],
                [Sortie(0, [2], 0, 0, 400.0, 0), Sortie(1, [3], 0, 0, 900.0, 0)],
            ),
            TruckRoute(1, [Stop(4, True)], []),
        ],
    )
    events = (SpeedEvent((0, 1), 0.0, 1200.0, 0.75),)
    base = simulate(plan, world, SpeedModel(world.params, events, 0.0))
    owners = _owners(plan)
    rng = random.Random(4)
    seen = set()
    for _ in range(48):
        moved = _alns_move(plan, world, rng, 0.0, base, events)
        assert _owners(moved) == owners
        assert len(moved.all_customers()) == len(plan.all_customers())
        assert not any(truck.waits for truck in plan.trucks)
        for truck in moved.trucks:
            for sortie in truck.sorties:
                assert 0 <= sortie.recovery_index < len(truck.stops)
                cid = truck.stops[sortie.recovery_index].customer_id
                assert cid in world.customers
                assert cid in set(truck.assigned_customers())
        if any(truck.waits for truck in moved.trucks):
            seen.add("wait")
        if any(getattr(truck, "leg_bans", None) for truck in moved.trucks):
            seen.add("reroute")
        if any(getattr(stop, "_recovery_order", None) for truck in moved.trucks for stop in truck.stops):
            seen.add("reorder")
        launches = [(s.launch_arc, round(s.launch_mileage, 3)) for s in moved.trucks[0].sorties]
        original = [(s.launch_arc, round(s.launch_mileage, 3)) for s in plan.trucks[0].sorties]
        if launches != original:
            seen.add("relaunch")
        if [s.recovery_index for s in moved.trucks[0].sorties] != [s.recovery_index for s in plan.trucks[0].sorties] or len(moved.trucks[0].stops) != len(plan.trucks[0].stops):
            seen.add("retarget")
    assert {"wait", "reroute", "reorder", "relaunch", "retarget"} <= seen

    if base.launches:
        t_now = max(item["t_sep"] for item in base.launches) + 1.0
        frozen = {
            (item["truck_id"], tuple(item["customers"])): (item["arc"], item["mileage"])
            for item in base.launches
            if item["t_sep"] <= t_now
        }
        for _ in range(20):
            moved = _alns_move(plan, world, rng, t_now, base, events)
            for truck in moved.trucks:
                for sortie in truck.sorties:
                    key = (truck.truck_id, tuple(sortie.customers))
                    if key not in frozen:
                        continue
                    arc_id, mileage = frozen[key]
                    assert sortie.launch_arc == arc_id
                    assert sortie.launch_mileage == pytest.approx(mileage)


def test_fast_alns_seed_follows_the_experiment_seed_not_zero(monkeypatch):
    world = _world()
    plan = _safe_plan()
    seen = []

    class Spy(random.Random):
        def __init__(self, seed=None):
            seen.append(seed)
            super().__init__(0 if seed is None else seed)

    monkeypatch.setattr("td_synhgs.online.random.Random", Spy)
    kept = fast_alns(plan, world, (), 0.0, 1.0, seed=11)
    assert kept.kind == "maintain"
    assert seen == [11]
    defaulted = fast_alns(plan, world, (), 3.2, 1.0)
    assert seen[1] == plan.seed + 3

    captured = {}

    def policy(plan, world, events, t_now, budget_s, seed=None, **kwargs):
        del events, budget_s, kwargs
        captured["seed"] = seed
        captured["t"] = t_now
        result = simulate(plan, world, SpeedModel(world.params))
        from td_synhgs.online import Instruction

        return Instruction("maintain", "快速ALNS", plan, result, 0.0)

    events = (SpeedEvent((0,), 0.0, 100.0, 1.0),)
    replay(plan, world, events, policy, 1.0, seed=9)
    assert captured["seed"] == 9
    replay(plan, world, events, policy, 1.0)
    assert captured["seed"] == plan.seed
