"""2026-12-04 用户选定规则：仍可行就保持，窗口或电量不够、计划不可行时再改。"""

from __future__ import annotations

import pickle
from pathlib import Path

import pytest

from td_synhgs.events import placement_and_events
from td_synhgs.margins import assess_safety
from td_synhgs.online import paper_policy, wait_only
from td_synhgs.replay import replay
from td_synhgs.simulate import SimResult, StopTrace, simulate
from td_synhgs.speeds import SpeedEvent, SpeedModel

CACHE = Path(__file__).resolve().parents[1] / "outputs" / "preexperiment" / "offline_cache"


def _cached(name: str):
    path = CACHE / f"{name}.pkl"
    if not path.exists():
        pytest.skip(f"缺少班前缓存 {path}")
    packed = pickle.loads(path.read_bytes())
    return packed["solved"].plan, packed["world"]


def _events(plan, world, seed, amp):
    base = simulate(plan, world, SpeedModel(world.params))
    events, _ = placement_and_events(plan, world, seed, world.params, amp, result=base)
    return events


def test_margin_definition_matches_simulate_violations():
    """U−r < 0 与 simulate 的 window 违规一致；电量余量 < 0 与 energy_reserve 一致。"""
    plan, world = _cached("C101-50/seed2/TD-SynHGS")
    events = _events(plan, world, 2, 0.25)
    shocked = simulate(plan, world, SpeedModel(world.params, events, None))
    status = assess_safety(shocked)
    assert ("window" in shocked.violations) == status.window_insufficient
    assert ("energy_reserve" in shocked.violations) == status.energy_insufficient


def test_depot_traces_do_not_count_as_window_or_energy_problem():
    traces = [
        StopTrace(0, None, "depot_out", 0, 10, 130, 0, [{"U": 0.0, "r": 50.0, "sigma": 30.0}], -1.0),
        StopTrace(0, None, "depot_in", 200, 200, 200, 100, [{"U": 0.0, "r": 50.0, "sigma": 30.0}], -1.0),
    ]
    result = SimResult(True, [], 1, 1, 1, 1, 0, 200, 0.1, traces, [200.0])
    status = assess_safety(result)
    assert not status.needs_repair


def test_tight_but_positive_margins_do_not_trigger_repair():
    traces = [
        StopTrace(0, 1, "customer", 20, 80, 200, 100, [{"U": 105.0, "r": 100.0, "sigma": 30.0}], 0.01),
    ]
    result = SimResult(True, [], 1, 1, 1, 1, 0, 200, 0.1, traces, [200.0])
    status = assess_safety(result)
    assert status.min_window_margin_s == pytest.approx(5.0)
    assert status.min_energy_margin_kwh == pytest.approx(0.01)
    assert not status.needs_repair


def test_no_event_means_no_review_and_no_change():
    plan, world = _cached("C101-50/seed2/TD-SynHGS")
    for policy in (paper_policy, wait_only):
        outcome = replay(plan, world, (), policy, 1.0)
        assert outcome.log == []
        assert outcome.plan is plan


def test_visible_event_but_still_safe_paper_maintains_like_wait_only():
    """C101-50 seed3 Q-HGALNS：25% 扰动后仍可行且窗口、电量都够。"""
    plan, world = _cached("C101-50/seed3/Q-HGALNS")
    events = _events(plan, world, 3, 0.25)
    realized = simulate(plan, world, SpeedModel(world.params, events, None))
    assert realized.feasible and not assess_safety(realized).needs_repair
    paper = replay(plan, world, events, paper_policy, 3.0)
    wait = replay(plan, world, events, wait_only, 3.0)
    assert paper.log, "事件可见后应至少审视一次"
    assert all(item.instruction == "maintain" for item in paper.log)
    assert paper.plan is plan
    assert paper.final.cost == pytest.approx(wait.final.cost)


def test_broken_window_and_energy_paper_repairs_and_separates_from_wait_only():
    """C101-50 seed2 TD-SynHGS：25% 走廊减速使接机窗口和电量都不够。"""
    plan, world = _cached("C101-50/seed2/TD-SynHGS")
    events = _events(plan, world, 2, 0.25)
    realized = simulate(plan, world, SpeedModel(world.params, events, None))
    status = assess_safety(realized)
    assert status.window_insufficient and status.energy_insufficient
    paper = replay(plan, world, events, paper_policy, 3.0)
    wait = replay(plan, world, events, wait_only, 3.0)
    assert all(item.instruction != "maintain" for item in paper.log)
    assert paper.final.feasible
    assert not assess_safety(paper.final).needs_repair
    assert not wait.final.feasible
    assert paper.final.cost < wait.final.cost
    assert set(paper.plan.all_customers()) == set(plan.all_customers())
    for before, after in zip(plan.trucks, paper.plan.trucks):
        assert set(before.assigned_customers()) == set(after.assigned_customers())
