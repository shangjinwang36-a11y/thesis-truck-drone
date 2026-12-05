"""本文在线方法加强：零界仍保持，剩余时间继续组合局部修复，到时留下最好可行解。"""

from __future__ import annotations

import importlib.util
import time
from copy import deepcopy
from pathlib import Path

import pytest

from td_synhgs.deadline import DeadlineExceeded
from td_synhgs.margins import assess_safety
from td_synhgs.online import (
    Instruction,
    _improve_incumbent,
    beam_search,
    layer1,
    paper_policy,
)
from td_synhgs.simulate import simulate
from td_synhgs.speeds import SpeedEvent, SpeedModel


def _load_helpers():
    path = Path(__file__).with_name("test_fast_alns_alignment.py")
    spec = importlib.util.spec_from_file_location("paper_method_alignment_helpers", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


_helpers = _load_helpers()
_world = _helpers._world
_safe_plan = _helpers._safe_plan
_window_plan = _helpers._window_plan
_fake_result = _helpers._fake_result


def test_original_plan_is_maintained_when_it_is_still_good(monkeypatch):
    world = _world()
    plan = _safe_plan()
    events = (SpeedEvent((0,), 0.0, 1200.0, 1.05),)
    shocked = simulate(plan, world, SpeedModel(world.params, events, 0.0))
    assert shocked.feasible and not assess_safety(shocked, 0.0).needs_repair

    def forbidden(*args, **kwargs):
        raise AssertionError("原计划仍满足零界时不应再搜索")

    monkeypatch.setattr("td_synhgs.online.layer1", forbidden)
    monkeypatch.setattr("td_synhgs.online._improve_incumbent", forbidden)
    monkeypatch.setattr("td_synhgs.online.beam_search", forbidden)
    instr = paper_policy(plan, world, events, 0.0, 1.0)
    assert instr.kind == "maintain"
    assert instr.plan is plan
    assert instr.result is not None and instr.result.feasible
    assert instr.result.cost == pytest.approx(shocked.cost)


def test_successful_layer1_keeps_using_the_remaining_budget(monkeypatch):
    world = _world()
    origin = _window_plan()
    origin._tag = "origin"
    first = _window_plan()
    first.trucks[0].sorties[0].launch_mileage = 800.0
    first._tag = "first"
    second = deepcopy(first)
    second.trucks[0].waits[0] = 30.0
    second._tag = "second"
    calls = {}

    def fake_layer1(plan, *args, **kwargs):
        del plan, args, kwargs
        return Instruction("relaunch", "本文在线方法-第一层", first, _fake_result(True, 80.0), 0.01, "重选连续放飞里程")

    def fake_improve(plan, result, kind, note, *args, **kwargs):
        del result, kind, note, args, kwargs
        calls["improve"] = plan
        assert plan is first
        return Instruction(
            "wait",
            "本文在线方法-第一层",
            second,
            _fake_result(True, 30.0),
            0.02,
            "重选连续放飞里程；本站等待",
        )

    def fake_beam(plan, *args, **kwargs):
        del args, kwargs
        calls["beam"] = plan
        return Instruction("infeasible", "本文在线方法-束搜索", plan, None, 0.01, "没有更好的束搜索方案")

    def fake_simulate(plan, *args, **kwargs):
        del args, kwargs
        tag = getattr(plan, "_tag", "")
        if tag == "second":
            return _fake_result(True, 30.0)
        if tag == "first":
            return _fake_result(True, 80.0)
        return _fake_result(False, 1_000_000.0)

    monkeypatch.setattr("td_synhgs.online.layer1", fake_layer1)
    monkeypatch.setattr("td_synhgs.online._improve_incumbent", fake_improve)
    monkeypatch.setattr("td_synhgs.online.beam_search", fake_beam)
    monkeypatch.setattr("td_synhgs.online.simulate", fake_simulate)
    instr = paper_policy(origin, world, (), 0.0, 1.0)
    assert calls["improve"] is first
    assert calls["beam"] is second
    assert instr.plan is second
    assert instr.result is not None and instr.result.feasible
    assert instr.result.cost == pytest.approx(30.0)
    assert instr.kind != "infeasible"
    assert instr.result.cost < 80.0


def test_timeout_returns_the_feasible_candidate_already_found(monkeypatch):
    world = _world()
    origin = _window_plan()
    origin._tag = "origin"
    found = _window_plan()
    found.trucks[0].waits[0] = 60.0
    found._tag = "found"

    def fake_layer1(plan, *args, **kwargs):
        del plan, args, kwargs
        return Instruction("wait", "本文在线方法-第一层", found, _fake_result(True, 12.0), 0.01, "本站等待")

    def fake_improve(*args, **kwargs):
        del args, kwargs
        raise DeadlineExceeded()

    def fake_simulate(plan, *args, **kwargs):
        del args, kwargs
        if getattr(plan, "_tag", "") == "found":
            return _fake_result(True, 12.0)
        return _fake_result(False, 1_000_000.0)

    monkeypatch.setattr("td_synhgs.online.layer1", fake_layer1)
    monkeypatch.setattr("td_synhgs.online._improve_incumbent", fake_improve)
    monkeypatch.setattr("td_synhgs.online.simulate", fake_simulate)
    instr = paper_policy(origin, world, (), 0.0, 1.0)
    assert instr.kind != "infeasible"
    assert instr.result is not None and instr.result.feasible
    assert instr.result.cost == pytest.approx(12.0)
    assert instr.plan is found
    assert "已到在线时限" not in (instr.note or "")


def test_two_legal_local_operators_compose_on_one_repair(monkeypatch):
    world = _world()
    origin = _window_plan()
    origin._tag = "origin"
    relaunch = _window_plan()
    relaunch.trucks[0].sorties[0].launch_mileage = 800.0
    relaunch._tag = "relaunch"
    composed = deepcopy(relaunch)
    composed.trucks[0].waits[1] = 30.0
    composed._tag = "composed"

    def fake_iter(plan, source, world, events, t_now, speed, until, kinds=None, path_deadline=None):
        del source, world, events, t_now, speed, until, path_deadline
        allowed = set(kinds) if kinds is not None else {"wait", "relaunch", "reroute", "move_recovery", "reorder"}
        tag = getattr(plan, "_tag", "")
        if tag == "origin" and "relaunch" in allowed:
            yield ("relaunch", relaunch, "重选连续放飞里程")
        if tag == "relaunch" and "wait" in allowed:
            yield ("wait", composed, "本站等待")

    def fake_simulate(plan, *args, **kwargs):
        del args, kwargs
        tag = getattr(plan, "_tag", "")
        if tag == "composed":
            return _fake_result(True, 40.0)
        if tag == "relaunch":
            return _fake_result(True, 100.0)
        return _fake_result(False, 1_000_000.0)

    monkeypatch.setattr("td_synhgs.online._iter_local_repairs", fake_iter)
    monkeypatch.setattr("td_synhgs.online.simulate", fake_simulate)
    instr = layer1(origin, world, (), 0.0, 1.0)
    assert instr.plan is composed
    assert instr.result is not None and instr.result.cost == pytest.approx(40.0)
    assert not assess_safety(instr.result).needs_repair
    assert instr.plan.trucks[0].sorties[0].launch_mileage == pytest.approx(800.0)
    assert instr.plan.trucks[0].waits.get(1) == pytest.approx(30.0)
    assert origin.trucks[0].sorties[0].launch_mileage != pytest.approx(800.0)
    assert not origin.trucks[0].waits
    assert "重选连续放飞里程" in instr.note
    assert "本站等待" in instr.note

    direct = _improve_incumbent(
        relaunch,
        _fake_result(True, 100.0),
        "relaunch",
        "重选连续放飞里程",
        world,
        (),
        0.0,
        deadline=time.perf_counter() + 2.0,
        origin_plan=origin,
        origin_result=_fake_result(False, 1_000_000.0),
    )
    assert direct.plan is composed
    assert direct.result is not None and direct.result.cost == pytest.approx(40.0)


def test_beam_keeps_the_best_rank_instead_of_the_first_feasible(monkeypatch):
    world = _world()
    origin = _window_plan()

    def fake_split(truck, result, t_now):
        del truck, result, t_now
        return [], [1, 3], []

    def fake_materialize(plan, world, truck_id, fixed, pending, choices, kept_sorties=None):
        del world, truck_id, fixed, pending, kept_sorties
        trial = deepcopy(plan)
        trial._choices = tuple(choices)
        return trial

    def fake_simulate(plan, *args, **kwargs):
        del args, kwargs
        choices = getattr(plan, "_choices", None)
        if not choices:
            return _fake_result(False, 500.0)
        if len(choices) < 2:
            return _fake_result(False, 400.0)
        modes = tuple(choice[0] for choice in choices)
        if modes == ("ground", "ground"):
            return _fake_result(True, 80.0)
        return _fake_result(True, 50.0)

    monkeypatch.setattr("td_synhgs.online._split_remaining", fake_split)
    monkeypatch.setattr("td_synhgs.online._materialize", fake_materialize)
    monkeypatch.setattr("td_synhgs.online.simulate", fake_simulate)
    instr = beam_search(origin, world, (), 0.0, 1.0, 8, affected_ids=[0])
    assert instr.kind == "beam"
    assert instr.result is not None and instr.result.feasible
    assert instr.result.cost == pytest.approx(50.0)
    assert any(choice[0] != "ground" for choice in instr.plan._choices)


def test_beam_does_not_drop_a_better_incumbent(monkeypatch):
    world = _world()
    origin = _window_plan()

    def fake_split(truck, result, t_now):
        del truck, result, t_now
        return [], [1, 3], []

    def fake_materialize(plan, world, truck_id, fixed, pending, choices, kept_sorties=None):
        del world, truck_id, fixed, pending, kept_sorties
        trial = deepcopy(plan)
        trial._choices = tuple(choices)
        return trial

    def fake_simulate(plan, *args, **kwargs):
        del args, kwargs
        if getattr(plan, "_choices", None):
            return _fake_result(True, 50.0)
        return _fake_result(True, 10.0)

    monkeypatch.setattr("td_synhgs.online._split_remaining", fake_split)
    monkeypatch.setattr("td_synhgs.online._materialize", fake_materialize)
    monkeypatch.setattr("td_synhgs.online.simulate", fake_simulate)
    instr = beam_search(origin, world, (), 0.0, 1.0, 8, affected_ids=[0])
    assert instr.plan is origin
    assert instr.result is not None and instr.result.feasible
    assert instr.result.cost == pytest.approx(10.0)
