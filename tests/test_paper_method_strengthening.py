"""本文在线方法加强：零界仍保持，剩余时间继续组合局部修复，到时留下最好可行解。"""

from __future__ import annotations

import importlib.util
import time
from copy import deepcopy
from pathlib import Path

import pytest

from td_synhgs.deadline import DeadlineExceeded, active_limit, arm_wall, check_deadline, disarm_wall
from td_synhgs.margins import assess_safety
from td_synhgs.online import (
    Instruction,
    _improve_incumbent,
    beam_search,
    layer1,
    paper_policy,
)
from td_synhgs.simulate import SimResult, StopTrace, simulate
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


def _ranked_result(feasible: bool, cost: float, window: list[dict], command_s: float = 1.0e9) -> SimResult:
    trace = StopTrace(0, 1, "customer", 10.0, 40.0, 80.0, command_s, window, 0.2, 0)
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


def test_search_returns_the_feasible_incumbent_not_no_repair(monkeypatch):
    """一旦有可行修复，正常结束也必须交回它，不能收尾改成「没有可行修复」。"""
    world = _world()
    origin = _window_plan()
    origin._tag = "origin"
    cheap = _window_plan()
    cheap.trucks[0].sorties[0].recovery_index = 0
    cheap._tag = "cheap"
    worse = deepcopy(cheap)
    worse.trucks[0].waits[0] = 30.0
    worse._tag = "worse"
    calls = {}
    cheap_result = _ranked_result(True, 100.0, [{"U": 80.0, "r": 20.0, "sigma": 30.0}])

    def fake_layer1(plan, *args, **kwargs):
        del plan, args, kwargs
        return Instruction("move_recovery", "本文在线方法-第一层", cheap, cheap_result, 0.01, "改约接机点")

    def fake_improve(plan, *args, **kwargs):
        del plan, args, kwargs
        return Instruction("wait", "本文在线方法-第一层", worse, _ranked_result(True, 180.0, [{"U": 80.0, "r": 20.0, "sigma": 30.0}]), 0.01, "改约接机点；本站等待")

    def fake_beam(plan, *args, **kwargs):
        del args, kwargs
        calls["beam"] = plan
        return Instruction("infeasible", "本文在线方法-束搜索", plan, None, 0.01, "没有更好的束搜索方案")

    def fake_simulate(plan, *args, **kwargs):
        del args, kwargs
        if getattr(plan, "_tag", "") == "cheap":
            return cheap_result
        return _ranked_result(False, 1_000_000.0, [{"U": 0.0, "r": 20.0, "sigma": 30.0}])

    monkeypatch.setattr("td_synhgs.online.layer1", fake_layer1)
    monkeypatch.setattr("td_synhgs.online._improve_incumbent", fake_improve)
    monkeypatch.setattr("td_synhgs.online.beam_search", fake_beam)
    monkeypatch.setattr("td_synhgs.online.simulate", fake_simulate)
    instr = paper_policy(origin, world, (), 0.0, 3.0)
    assert calls["beam"] is cheap
    assert instr.plan is cheap
    assert instr.result is not None and instr.result.feasible
    assert instr.result.cost == pytest.approx(100.0)
    assert instr.kind != "infeasible"
    assert "没有可行修复" not in (instr.note or "")


def test_longer_budget_does_not_drop_a_feasible_incumbent(monkeypatch):
    """同一修复下，5 秒不能比 1 秒更差，也不能把已经可行的方案搜没。"""
    world = _world()
    origin = _window_plan()
    origin._tag = "origin"
    cheap = _window_plan()
    cheap._tag = "cheap"
    dear = deepcopy(cheap)
    dear.trucks[0].waits[1] = 60.0
    dear._tag = "dear"
    t_now = 100.0
    # 已完成的坏窗口在 t=0 会把便宜方案判成“不够”，在决策时刻则不再计入。
    cheap_window = [{"U": 0.0, "r": 10.0, "sigma": 30.0}]
    dear_window = [{"U": 200.0, "r": 20.0, "sigma": 30.0}]
    cheap_result = _ranked_result(True, 1517.79, cheap_window)
    dear_result = _ranked_result(True, 1562.67, dear_window)

    def fake_layer1(plan, *args, **kwargs):
        del plan, args, kwargs
        return Instruction("move_recovery", "本文在线方法-第一层", cheap, cheap_result, 0.01, "改约接机点")

    def fake_improve(plan, result, kind, note, *args, **kwargs):
        del plan, result, kind, note, args, kwargs
        return Instruction("move_recovery", "本文在线方法-第一层", cheap, cheap_result, 0.01, "改约接机点")

    def fake_beam(plan, *args, **kwargs):
        del plan, args, kwargs
        return Instruction("beam", "本文在线方法-束搜索", dear, dear_result, 0.01, "K=8")

    def fake_simulate(plan, *args, **kwargs):
        del args, kwargs
        tag = getattr(plan, "_tag", "")
        if tag == "cheap":
            return cheap_result
        if tag == "dear":
            return dear_result
        return _ranked_result(False, 1_000_000.0, [{"U": 0.0, "r": 20.0, "sigma": 30.0}])

    monkeypatch.setattr("td_synhgs.online.layer1", fake_layer1)
    monkeypatch.setattr("td_synhgs.online._improve_incumbent", fake_improve)
    monkeypatch.setattr("td_synhgs.online.beam_search", fake_beam)
    monkeypatch.setattr("td_synhgs.online.simulate", fake_simulate)
    short = paper_policy(origin, world, (), t_now, 1.0)
    long = paper_policy(origin, world, (), t_now, 5.0)
    assert short.result is not None and short.result.feasible
    assert long.result is not None and long.result.feasible
    assert short.plan is cheap and long.plan is cheap
    assert long.result.cost <= short.result.cost + 1e-6
    assert long.result.cost == pytest.approx(1517.79)
    assert "没有可行修复" not in (long.note or "")
    assert "K=8" not in (long.note or "")


def test_dearer_beam_does_not_replace_a_cheaper_local_repair(monkeypatch):
    """更贵的 K=8 不能换掉更便宜、而且在当前时刻窗口已经够的局部修复。"""
    world = _world()
    origin = _window_plan()
    origin._tag = "origin"
    local = _window_plan()
    local.trucks[0].sorties[0].launch_mileage = 800.0
    local._tag = "local"
    beam_plan = deepcopy(local)
    beam_plan.trucks[0].waits[0] = 30.0
    beam_plan._tag = "beam"
    t_now = 100.0
    local_result = _ranked_result(True, 1517.79, [{"U": 0.0, "r": 10.0, "sigma": 30.0}])
    beam_result = _ranked_result(True, 1562.67, [{"U": 200.0, "r": 20.0, "sigma": 30.0}])
    assert _helpers._rank(local_result, local) > _helpers._rank(beam_result, beam_plan)
    assert _helpers._rank(local_result, local, t_now) < _helpers._rank(beam_result, beam_plan, t_now)

    def fake_layer1(plan, *args, **kwargs):
        del plan, args, kwargs
        return Instruction("relaunch", "本文在线方法-第一层", local, local_result, 0.01, "重选连续放飞里程")

    def fake_improve(plan, result, kind, note, *args, **kwargs):
        del result, kind, note, args, kwargs
        return Instruction("relaunch", "本文在线方法-第一层", plan, local_result, 0.01, "重选连续放飞里程")

    def fake_beam(plan, *args, **kwargs):
        del plan, args, kwargs
        return Instruction("beam", "本文在线方法-束搜索", beam_plan, beam_result, 0.01, "K=8")

    def fake_simulate(plan, *args, **kwargs):
        del args, kwargs
        tag = getattr(plan, "_tag", "")
        if tag == "local":
            return local_result
        if tag == "beam":
            return beam_result
        return _ranked_result(False, 1_000_000.0, [{"U": 0.0, "r": 20.0, "sigma": 30.0}])

    monkeypatch.setattr("td_synhgs.online.layer1", fake_layer1)
    monkeypatch.setattr("td_synhgs.online._improve_incumbent", fake_improve)
    monkeypatch.setattr("td_synhgs.online.beam_search", fake_beam)
    monkeypatch.setattr("td_synhgs.online.simulate", fake_simulate)
    instr = paper_policy(origin, world, (), t_now, 5.0)
    assert instr.plan is local
    assert instr.result is not None and instr.result.feasible
    assert instr.result.cost == pytest.approx(1517.79)
    assert instr.kind != "infeasible"
    assert "K=8" not in (instr.note or "")
    assert "没有可行修复" not in (instr.note or "")


def test_relaunch_deadline_does_not_skip_recovery(monkeypatch):
    """重选放飞的最短路到时，不能取消后面的改约接机。"""
    world = _world()
    plan = _window_plan()
    calls = []

    def exploding_launch(*args, **kwargs):
        del args, kwargs
        calls.append("launch")
        raise DeadlineExceeded()

    def record_apply(*args, **kwargs):
        del args, kwargs
        calls.append("apply")
        return None

    monkeypatch.setattr("td_synhgs.online._launch_options", exploding_launch)
    monkeypatch.setattr("td_synhgs.online.apply_recovery", record_apply)
    layer1(plan, world, (), 0.0, 1.0, compose=False)
    assert "launch" in calls
    assert "apply" in calls


def test_longer_budget_keeps_the_short_budget_repair(monkeypatch):
    """5 秒的第一拍不得比 1 秒更长，否则会错过较短预算已经找到的改约。"""
    world = _world()
    origin = _window_plan()
    origin._tag = "origin"
    repaired = _window_plan()
    repaired.trucks[0].waits[0] = 30.0
    repaired._tag = "repaired"
    bad = _ranked_result(False, 1_000_000.0, [{"U": 0.0, "r": 20.0, "sigma": 30.0}])
    good = _ranked_result(True, 523.44, [{"U": 80.0, "r": 20.0, "sigma": 30.0}])
    marks: list[float] = []

    def fake_iter(plan, source, world, events, t_now, speed, until, kinds=None, path_deadline=None):
        del source, world, events, t_now, speed, path_deadline
        allowed = set(kinds) if kinds is not None else {"wait"}
        if allowed == {"wait"}:
            marks.append(until - time.perf_counter())
            return
            yield
        if "move_recovery" in allowed and getattr(plan, "_tag", "") == "origin":
            yield ("move_recovery", repaired, "改约接机点")

    def fake_simulate(plan, *args, **kwargs):
        del args, kwargs
        if getattr(plan, "_tag", "") == "repaired":
            return good
        return bad

    def fake_beam(*args, **kwargs):
        del args, kwargs
        return Instruction("infeasible", "本文在线方法-束搜索", origin, None, 0.0, "没有更好的束搜索方案")

    monkeypatch.setattr("td_synhgs.online._iter_local_repairs", fake_iter)
    monkeypatch.setattr("td_synhgs.online.simulate", fake_simulate)
    monkeypatch.setattr("td_synhgs.online.beam_search", fake_beam)
    short = paper_policy(origin, world, (), 0.0, 1.0)
    short_wait = marks[0]
    marks.clear()
    long = paper_policy(origin, world, (), 0.0, 5.0)
    assert short.result is not None and short.result.feasible
    assert long.result is not None and long.result.feasible
    assert short.plan is repaired and long.plan is repaired
    assert long.result.cost <= short.result.cost + 1e-6
    assert "没有可行修复" not in (long.note or "")
    # 1 秒搜索窗口 0.9 秒，等待阶段约占 0.27 秒。5 秒若按总预算放大，会变成约 1.35 秒。
    assert 0.15 < short_wait < 0.45
    assert 0.15 < marks[0] < 0.45
    assert short.elapsed_s < 0.5
    assert long.elapsed_s < 0.5


def test_overrun_keeps_best_and_stops_at_the_wall(monkeypatch):
    """当前动作撞上墙钟时，停掉这一动作并交回已经找到的可行修复。"""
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
        started = time.perf_counter()
        while time.perf_counter() - started < 2.0:
            check_deadline(None)
        raise AssertionError("墙钟没有截住后续动作")

    def fake_simulate(plan, *args, **kwargs):
        del args, kwargs
        if getattr(plan, "_tag", "") == "found":
            return _fake_result(True, 12.0)
        return _fake_result(False, 1_000_000.0)

    monkeypatch.setattr("td_synhgs.online.layer1", fake_layer1)
    monkeypatch.setattr("td_synhgs.online._improve_incumbent", fake_improve)
    monkeypatch.setattr("td_synhgs.online.simulate", fake_simulate)
    started = time.perf_counter()
    instr = paper_policy(origin, world, (), 0.0, 0.25)
    assert time.perf_counter() - started < 0.6
    assert instr.plan is found
    assert instr.result is not None and instr.result.feasible
    assert instr.result.cost == pytest.approx(12.0)
    assert instr.kind != "infeasible"
    assert "没有可行修复" not in (instr.note or "")


def test_armed_wall_stops_a_stalling_travel_time():
    """分段行程时间在墙钟武装后不能把 10 万步跑完。"""
    from td_synhgs.physics import SpeedChange, igp_travel_time

    previous = arm_wall(time.perf_counter() + 0.05)
    calls = {"n": 0}

    def stall(t):
        calls["n"] += 1
        if calls["n"] % 200 == 0:
            time.sleep(0.01)
        return SpeedChange(0.001, t + 1e-9)

    try:
        started = time.perf_counter()
        with pytest.raises(DeadlineExceeded):
            igp_travel_time(0.0, 10_000.0, stall)
        assert time.perf_counter() - started < 0.4
        assert calls["n"] < 100_000
    finally:
        disarm_wall(previous)


def test_repeated_one_second_calls_keep_the_same_feasible_repair(monkeypatch):
    """同一输入连叫多次，1 秒不能一会儿可行、一会儿「已到在线时限」。

    已经开始的那次评分要越过阶段截止一小段，差几毫秒仍交回同一个修复。
    """
    world = _world()
    origin = _window_plan()
    origin._tag = "origin"
    repaired = _window_plan()
    repaired.trucks[0].waits[0] = 30.0
    repaired._tag = "repaired"
    bad = _ranked_result(False, 1_000_000.0, [{"U": 0.0, "r": 20.0, "sigma": 30.0}])
    good = _ranked_result(True, 523.4775, [{"U": 80.0, "r": 20.0, "sigma": 30.0}])

    def fake_iter(plan, source, world, events, t_now, speed, until, kinds=None, path_deadline=None):
        del source, world, events, t_now, speed, path_deadline
        allowed = set(kinds) if kinds is not None else set()
        if allowed == {"move_recovery"} and getattr(plan, "_tag", "") == "origin":
            phase_ends.append(until)
            yield ("move_recovery", repaired, "改约接机点")

    def fake_simulate(plan, *args, **kwargs):
        del args
        if getattr(plan, "_tag", "") == "repaired":
            score_deadlines.append(kwargs.get("deadline"))
            return good
        return bad

    def fake_beam(*args, **kwargs):
        del args, kwargs
        return Instruction("infeasible", "本文在线方法-束搜索", origin, None, 0.0, "没有更好的束搜索方案")

    monkeypatch.setattr("td_synhgs.online._iter_local_repairs", fake_iter)
    monkeypatch.setattr("td_synhgs.online.simulate", fake_simulate)
    monkeypatch.setattr("td_synhgs.online.beam_search", fake_beam)
    first = None
    for _ in range(8):
        phase_ends = []
        score_deadlines = []
        instr = paper_policy(origin, world, (), 0.0, 1.0)
        assert instr.result is not None and instr.result.feasible
        assert instr.plan is repaired
        assert instr.result.cost == pytest.approx(523.4775)
        assert "已到在线时限" not in (instr.note or "")
        assert "没有可行修复" not in (instr.note or "")
        assert phase_ends and score_deadlines
        assert score_deadlines[-1] >= phase_ends[-1] + 0.05
        if first is None:
            first = instr
        assert instr.result.cost == pytest.approx(first.result.cost)


def test_unfinished_search_is_not_reported_as_no_repair_while_budget_remains(monkeypatch):
    """5 秒不能在大约 3.6 秒、还没有可行解时正常结束成「没有可行修复」。

    最后一拍留给束搜索；束搜索没有接上时，剩余预算要继续交给局部搜索。
    """
    world = _world()
    origin = _window_plan()
    bad = _ranked_result(False, 1_000_000.0, [{"U": 0.0, "r": 20.0, "sigma": 30.0}])
    deadlines = []

    def fake_layer1(plan, *args, **kwargs):
        del args, kwargs
        instr = Instruction(
            "layer1_failed", "本文在线方法-第一层", plan, bad, 0.01, "第一层没有找到可行修复",
        )
        instr._seed_plan = plan
        instr._seed_result = bad
        instr._seed_kind = "layer1_failed"
        instr._seed_note = instr.note
        instr._seen = set()
        return instr

    def fake_improve(plan, result, kind, note, world, events, t_now, deadline, **kwargs):
        del plan, result, kind, note, world, events, t_now, kwargs
        deadlines.append(deadline)
        return Instruction("layer1_failed", "本文在线方法-第一层", origin, bad, 0.01, "未改进")

    def fake_beam(*args, **kwargs):
        del args, kwargs
        return Instruction("infeasible", "本文在线方法-束搜索", origin, None, 0.0, "没有更好的束搜索方案")

    def fake_simulate(plan, *args, **kwargs):
        del plan, args, kwargs
        return bad

    monkeypatch.setattr("td_synhgs.online.layer1", fake_layer1)
    monkeypatch.setattr("td_synhgs.online._improve_incumbent", fake_improve)
    monkeypatch.setattr("td_synhgs.online.beam_search", fake_beam)
    monkeypatch.setattr("td_synhgs.online.simulate", fake_simulate)
    started = time.perf_counter()
    paper_policy(origin, world, (), 0.0, 5.0)
    # 终检预留 10%，搜索截止约在 4.5 秒。停在束搜索预留（约 3.6 秒）时这个断言失败。
    assert deadlines
    assert max(deadlines) - started > 4.0


def test_search_uses_the_beam_reserve_when_nothing_feasible_was_found(monkeypatch):
    """局部动作一直有候选、束搜索又没接上时，不能在搜索截止前写成「没有可行修复」。"""
    world = _world()
    origin = _window_plan()
    bad = _ranked_result(False, 1_000_000.0, [{"U": 0.0, "r": 20.0, "sigma": 30.0}])

    def fake_iter(plan, source, world, events, t_now, speed, until, kinds=None, path_deadline=None):
        del plan, source, world, events, t_now, speed, kinds, path_deadline
        while time.perf_counter() < until:
            yield ("wait", origin, "本站等待")

    def fake_simulate(plan, *args, **kwargs):
        del plan, args, kwargs
        return bad

    def fake_beam(*args, **kwargs):
        del args, kwargs
        return Instruction("infeasible", "本文在线方法-束搜索", origin, None, 0.0, "没有更好的束搜索方案")

    monkeypatch.setattr("td_synhgs.online._iter_local_repairs", fake_iter)
    monkeypatch.setattr("td_synhgs.online.simulate", fake_simulate)
    monkeypatch.setattr("td_synhgs.online.beam_search", fake_beam)
    started = time.perf_counter()
    instr = paper_policy(origin, world, (), 0.0, 2.0)
    elapsed = time.perf_counter() - started
    # 2 秒扣掉 10% 终检是 1.8 秒。若仍把最后一拍空给束搜索，大约 0.9 秒就返回。
    assert elapsed >= 1.5
    assert elapsed < 2.6
    assert instr.note == "已到在线时限"
    assert instr.result is None or not instr.result.feasible


def test_last_phase_of_a_one_second_call_scores_until_the_wall(monkeypatch):
    """1 秒最后一拍已经开始的评分要用到硬墙。停在阶段截止加 0.10 秒时，同一修复会有一半变成「已到在线时限」。"""
    world = _world()
    origin = _window_plan()
    origin._tag = "origin"
    repaired = _window_plan()
    repaired.trucks[0].waits[0] = 30.0
    repaired._tag = "repaired"
    bad = _ranked_result(False, 1_000_000.0, [{"U": 0.0, "r": 20.0, "sigma": 30.0}])
    good = _ranked_result(True, 1413.7393, [{"U": 80.0, "r": 20.0, "sigma": 30.0}])

    def fake_iter(plan, source, world, events, t_now, speed, until, kinds=None, path_deadline=None):
        del source, world, events, t_now, speed, path_deadline
        allowed = set(kinds) if kinds is not None else set()
        if allowed == {"move_recovery"} and getattr(plan, "_tag", "") == "origin":
            yield ("move_recovery", repaired, "改约接机点")

    def fake_simulate(plan, *args, **kwargs):
        del args
        if getattr(plan, "_tag", "") != "repaired":
            return bad
        wall = active_limit()
        deadline = kwargs.get("deadline")
        if wall is None or deadline is None or deadline < wall - 0.02:
            raise DeadlineExceeded()
        return good

    def fake_beam(*args, **kwargs):
        del args, kwargs
        return Instruction("infeasible", "本文在线方法-束搜索", origin, None, 0.0, "没有更好的束搜索方案")

    monkeypatch.setattr("td_synhgs.online._iter_local_repairs", fake_iter)
    monkeypatch.setattr("td_synhgs.online.simulate", fake_simulate)
    monkeypatch.setattr("td_synhgs.online.beam_search", fake_beam)
    for _ in range(8):
        instr = paper_policy(origin, world, (), 0.0, 1.0)
        assert instr.result is not None and instr.result.feasible
        assert instr.plan is repaired
        assert instr.result.cost == pytest.approx(1413.7393)
        assert "已到在线时限" not in (instr.note or "")


def test_five_second_tail_finishes_a_repair_short_slices_keep_aborting(monkeypatch):
    """需要一段连续时间的改约，3 秒的短拍做不完；5 秒对齐 3 秒之后要用整段尾部把它做完。"""
    world = _world()
    origin = _window_plan()
    origin._tag = "origin"
    repaired = _window_plan()
    repaired.trucks[0].waits[0] = 45.0
    repaired._tag = "repaired"
    bad = _ranked_result(False, 1_000_000.0, [{"U": 0.0, "r": 20.0, "sigma": 30.0}])
    good = _ranked_result(True, 1181.7334, [{"U": 80.0, "r": 20.0, "sigma": 30.0}])

    def fake_iter(plan, source, world, events, t_now, speed, until, kinds=None, path_deadline=None):
        del source, world, events, t_now, speed, until
        allowed = set(kinds) if kinds is not None else set()
        if "move_recovery" not in allowed or getattr(plan, "_tag", "") != "origin":
            return
        horizon = time.perf_counter() if path_deadline is None else path_deadline
        # 一拍最长 0.9 秒。短拍里的改约截止不会比这更远；整段尾部的改约截止在 4 秒外。
        if horizon - time.perf_counter() <= 1.2:
            return
        yield ("move_recovery", repaired, "改约接机点")

    def fake_simulate(plan, *args, **kwargs):
        del args, kwargs
        if getattr(plan, "_tag", "") == "repaired":
            return good
        return bad

    def fake_beam(*args, **kwargs):
        del args, kwargs
        return Instruction("infeasible", "本文在线方法-束搜索", origin, None, 0.0, "没有更好的束搜索方案")

    monkeypatch.setattr("td_synhgs.online._iter_local_repairs", fake_iter)
    monkeypatch.setattr("td_synhgs.online.simulate", fake_simulate)
    monkeypatch.setattr("td_synhgs.online.beam_search", fake_beam)
    short = paper_policy(origin, world, (), 0.0, 3.0)
    long = paper_policy(origin, world, (), 0.0, 5.0)
    assert short.result is None or not short.result.feasible
    assert "没有可行修复" in (short.note or "") or "已到在线时限" in (short.note or "")
    assert long.result is not None and long.result.feasible
    assert long.plan is repaired
    assert long.result.cost == pytest.approx(1181.7334)
    assert long.elapsed_s < 1.0
