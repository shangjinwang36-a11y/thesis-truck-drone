"""事件驱动的在线重排。

本文方法先做第一层局部修复。终检预留之前若还有时间，就在已找到的修复上
继续组合同一类合法局部动作，再从当前现任方案做限时束搜索。两条搜索都按
当前时刻的 `_rank` 保留最好，不在第一条可行处停下，也不用更差的候选覆盖
已经可行的方案；到时返回已有可行方案。分阶段时限按最短预算的搜索窗口
取一拍，更长预算先重复这一拍。前面几类动作不再越过阶段截止；贴着墙钟的
那一次评分可以用终检预留。最长预算在对齐次长预算之后若还没有可行解，剩余
时间按整段时限把被短拍掐断的动作做完。束搜索没有接上时，不在还有预算时
写成没有可行修复。
快速 ALNS 和仅原站等待是对照，不是本文方法。终检计入在线预算。
"""

from __future__ import annotations

import random
import time
from copy import deepcopy
from dataclasses import dataclass

from .deadline import DeadlineExceeded, active_limit, arm_wall, check_deadline, disarm_wall
from .plan import Plan, Sortie, Stop, TruckRoute, World
from .recovery import (
    apply_recovery,
    first_open_stop_index,
    iter_recovery_targets,
    recovery_already_done,
    truck_entered_depot,
)
from .routing import shortest_path
from .margins import assess_safety
from .simulate import SimResult, simulate
from .speeds import SpeedEvent, SpeedModel


@dataclass
class Instruction:
    kind: str
    method: str
    plan: Plan
    result: SimResult | None
    elapsed_s: float
    note: str = ""


def split_budget(total_s: float, fast_fraction: float, reserve_fraction: float) -> tuple[float, float]:
    """3 秒时快速核验 0.6 秒、终检预留 0.3 秒，对应比例 0.20 与 0.10。"""
    return total_s * fast_fraction, total_s * reserve_fraction


def _is_good(result: SimResult | None, t_now: float) -> bool:
    return result is not None and result.feasible and not assess_safety(result, t_now).needs_repair


def paper_policy(
    plan: Plan,
    world: World,
    events: tuple[SpeedEvent, ...],
    t_now: float,
    budget_s: float,
    beam_k: int | None = None,
    affected_ids: list[int] | None = None,
    critical_stops: list[tuple] | None = None,
    reasons: list[str] | None = None,
    previous_etas: dict | None = None,
) -> Instruction:
    """本文在线方法。

    用户选定规则：按当前已可见的实现车速重算后，整班仍可行且尚未完成的接机窗口、
    电量都够，就保持原计划；只有接机窗口不够、电量不够或整班不可行时才修复。
    修复仍是分层局部修复加限时束搜索 K=8：本站等待、重选放飞里程、改尚未执行路段、
    改约接机点、同车回收顺序。第一层先尽快得到可行修复；终检预留之前若还有时间，
    就以该修复为现任方案继续组合这些动作，再从现任方案做束搜索。两条搜索都按
    当前时刻的 `_rank` 更新，不在第一次成功时返回，也不把已经更优的可行方案
    换成更差的后续动作或束搜索。到时返回至今最好的可行方案。
    """
    started = time.perf_counter()
    wall = started + budget_s
    params = world.params
    fast_s, reserve_s = split_budget(budget_s, params.fast_verify_fraction, params.final_reserve_fraction)
    best: Instruction | None = None
    base: SimResult | None = None
    previous_wall = arm_wall(wall)

    def remember(instr: Instruction | None) -> None:
        nonlocal best
        if instr is None or instr.result is None or not instr.result.feasible:
            return
        if best is None or _rank(instr.result, instr.plan, t_now) < _rank(best.result, best.plan, t_now):
            best = instr

    def deliver(instr: Instruction) -> Instruction:
        checked = _final_check(instr.plan, world, events, t_now, started, budget_s, reserve_s)
        if instr.result is not None and checked is not None and checked.feasible:
            if _is_good(checked, t_now) or not _is_good(instr.result, t_now):
                instr.result = checked
        instr.elapsed_s = time.perf_counter() - started
        instr.method = "本文在线方法"
        if instr.result is not None and _is_good(instr.result, t_now):
            if instr.plan is plan:
                instr.kind = "maintain"
                instr.note = "重算后仍可行，接机窗口和电量都够"
            elif instr.kind in {"layer1_failed", "infeasible", "fallback"}:
                instr.kind = _operator_kind_from_note(instr.note)
            return instr
        if instr.result is not None and instr.result.feasible:
            same = instr.plan is plan
            detail = instr.note or instr.kind
            instr.kind = "fallback"
            instr.note = (
                "保底：" + ("原计划仍可行，但" if same else f"采用{detail}，但")
                + "没有找到让接机窗口和电量都够的方案（" + assess_safety(instr.result, t_now).summary() + "）"
            )
            return instr
        return Instruction("infeasible", "本文在线方法", plan, base, time.perf_counter() - started, "没有可行修复")

    try:
        try:
            base = simulate(plan, world, SpeedModel(params, events, t_now), deadline=wall)
            if not assess_safety(base, t_now).needs_repair:
                return Instruction("maintain", "本文在线方法", plan, base, time.perf_counter() - started, "重算后仍可行，接机窗口和电量都够")
            if base.feasible:
                remember(Instruction("fallback", "本文在线方法", plan, base, 0.0, "原计划"))
            # 第一层先用一拍分阶段时限尽快得到可行修复；更长预算重复这一拍，
            # 而不是把等待和重选放飞按总预算拉长。快速核验比例不再单独卡死第一层。
            del fast_s
            search_deadline = wall - reserve_s
            period = _fixed_period(params)
            span = search_deadline - started
            # 搜索窗口放得下两拍时，先留出最后一拍给束搜索。束搜索没用完时再把剩余时间还给局部搜索。
            local_cutoff = search_deadline - period if span > period + 0.02 else search_deadline
            # 最长预算先走完次长预算的搜索（1/3/5 秒时，5 秒先对齐 3 秒），
            # 仍无可行解时，剩余时间按整段时限把被短拍掐断的动作做完。
            reserve_frac = float(params.final_reserve_fraction)
            ladder = sorted(float(item) for item in params.budgets_s if float(item) > 0.0)
            prefix_budget = max((item for item in ladder if item < budget_s - 1e-6), default=None)
            use_wide_tail = (
                prefix_budget is not None
                and bool(ladder)
                and budget_s >= ladder[-1] - 1e-6
                and span > prefix_budget * (1.0 - reserve_frac) + 0.5
            )
            if use_wide_tail:
                stage_deadline = min(search_deadline, started + prefix_budget * (1.0 - reserve_frac))
                stage_span = stage_deadline - started
                stage_cutoff = stage_deadline - period if stage_span > period + 0.02 else stage_deadline
            else:
                stage_deadline = search_deadline
                stage_cutoff = local_cutoff
            layer = layer1(
                plan, world, events, t_now, max(0.05, budget_s - reserve_s),
                deadline=search_deadline, compose=False, known_base=base,
            )
            if layer.result is not None and layer.result.feasible:
                remember(layer)
            # 束搜索从接受规则下最好的可行方案出发。第一层或组合改进若没被接受，不能把出发点换走。
            incumbent_plan = best.plan if best is not None else plan
            seen = getattr(layer, "_seen", None)

            def compose(
                seed_plan: Plan,
                seed_result: SimResult | None,
                seed_kind: str,
                seed_note: str,
                deadline: float,
                schedule: str = "period",
            ) -> None:
                nonlocal incumbent_plan, seen
                if seed_result is None or time.perf_counter() >= deadline - 0.005:
                    return
                improved = _improve_incumbent(
                    seed_plan,
                    seed_result,
                    seed_kind,
                    seed_note,
                    world,
                    events,
                    t_now,
                    deadline,
                    seen=seen,
                    origin_plan=plan,
                    origin_result=base,
                    started=started,
                    schedule=schedule,
                )
                seen = getattr(improved, "_seen", seen)
                if improved.result is None or not improved.result.feasible:
                    return
                remember(improved)
                if best is improved:
                    incumbent_plan = improved.plan

            def seed_of(layer_instr: Instruction) -> tuple[Plan, SimResult | None, str, str]:
                return (
                    getattr(layer_instr, "_seed_plan", layer_instr.plan),
                    getattr(layer_instr, "_seed_result", layer_instr.result if layer_instr.result is not None else base),
                    getattr(layer_instr, "_seed_kind", layer_instr.kind),
                    getattr(layer_instr, "_seed_note", layer_instr.note),
                )

            # 还没有可行修复时也继续局部搜索：更长预算要先做完较短预算已经走到的动作。
            if time.perf_counter() < stage_cutoff - 0.005:
                compose(*seed_of(layer), stage_cutoff)
            remaining = stage_deadline - time.perf_counter()
            ids = affected_ids
            crit = critical_stops
            if ids is None:
                ids, crit = infer_affected(base, world, reasons, previous_etas)
            beamed: Instruction | None = None
            if remaining > 0.01 and _command_still_open(base, t_now, crit, ids):
                beamed = beam_search(
                    incumbent_plan, world, events, t_now, remaining, beam_k or params.beam_k,
                    affected_ids=ids, deadline=stage_deadline,
                )
                if beamed.kind == "beam" and beamed.result is not None and beamed.result.feasible:
                    remember(beamed)
                    if best is beamed and time.perf_counter() < stage_deadline - 0.005:
                        incumbent_plan = beamed.plan
                        compose(beamed.plan, beamed.result, "beam", beamed.note, stage_deadline)
            # 留给束搜索的这一段如果没有产生可行解，不能把这段预算空掉再报「没有可行修复」。
            # 已经有可行解时不再重开一轮，避免把已经接受的修复换掉。
            if (
                (best is None or best.result is None or not best.result.feasible)
                and time.perf_counter() < stage_deadline - 0.02
            ):
                compose(*seed_of(layer), stage_deadline)
            # 5 秒在对齐 3 秒之后仍无可行解：按预实验的整段比例把剩余时间给后面的动作，
            # 而不是再用 0.9 秒的短拍把同一次改约反复掐断。
            if (
                use_wide_tail
                and (best is None or best.result is None or not best.result.feasible)
                and time.perf_counter() < search_deadline - 0.02
            ):
                compose(*seed_of(layer), search_deadline, schedule="absolute")
                tail = search_deadline - time.perf_counter()
                if tail > 0.01 and _command_still_open(base, t_now, crit, ids):
                    beamed = beam_search(
                        incumbent_plan, world, events, t_now, tail, beam_k or params.beam_k,
                        affected_ids=ids, deadline=search_deadline,
                    )
                    if beamed.kind == "beam" and beamed.result is not None and beamed.result.feasible:
                        remember(beamed)
            if best is None or best.result is None or not best.result.feasible:
                note = "已到在线时限" if time.perf_counter() >= search_deadline - 1e-9 else "没有可行修复"
                return Instruction("infeasible", "本文在线方法", plan, base, time.perf_counter() - started, note)
            return deliver(best)
        except DeadlineExceeded:
            if best is not None and best.result is not None and best.result.feasible:
                best.elapsed_s = time.perf_counter() - started
                best.method = "本文在线方法"
                if _is_good(best.result, t_now) and best.kind in {"layer1_failed", "infeasible", "fallback"}:
                    best.kind = _operator_kind_from_note(best.note)
                elif not _is_good(best.result, t_now) and best.kind in {"layer1_failed", "infeasible"}:
                    best.kind = "fallback"
                return best
            return Instruction("infeasible", "本文在线方法", plan, base, time.perf_counter() - started, "已到在线时限")
    finally:
        disarm_wall(previous_wall)


def layer_baseline(plan, world, events, t_now, deadline: float | None = None) -> SimResult:
    return simulate(plan, world, SpeedModel(world.params, events, t_now), deadline=deadline)


def drone_customer_count(plan: Plan) -> int:
    return sum(len(sortie.customers) for truck in plan.trucks for sortie in truck.sorties)


def _rank(result: SimResult, plan: Plan, t_now: float = 0.0) -> tuple:
    """接受规则：先可行且窗口、电量都够；再费用优先；费用本质相同时优先更多合法空运客户。

    `t_now` 默认 0，与快速 ALNS 现有调用一致。本文方法传入决策时刻，已经完成的接机
    不再把更便宜的修复判成“窗口不够”，从而被更贵的束搜索换掉。
    """
    status = assess_safety(result, t_now)
    good = result.feasible and not status.window_insufficient and not status.energy_insufficient
    return (0 if good else 1, 0 if result.feasible else 1, round(result.cost, 6), -drone_customer_count(plan))


_LOCAL_KINDS = ("wait", "relaunch", "reroute", "move_recovery", "reorder")
# 一拍内五类动作的累计比例。比例乘的是最短预算的搜索窗口，不是本次总预算。
_PHASES = (
    ("wait", 0.3),
    ("relaunch", 0.55),
    ("reroute", 0.7),
    ("move_recovery", 0.95),
    ("reorder", None),
)


def _fixed_period(params) -> float:
    """一拍 = 配置里最短在线预算扣掉终检预留。1/3/5 秒时是 0.9 秒。"""
    reserve = float(params.final_reserve_fraction)
    ladder = [float(item) for item in params.budgets_s if float(item) > 0.0]
    base = min(ladder) if ladder else 1.0
    return max(0.05, base * (1.0 - reserve))


# 已经开始的一次评分可以越过本阶段截止这么多，用来吸收同一输入的耗时抖动。
# 固定 0.10 秒，不随总预算放大，所以 5 秒的第一拍仍和 1 秒对齐。
_INFLIGHT_GRACE_S = 0.10


def _phase_path_deadline(until: float, sweep_end: float) -> float:
    """生成下一个候选的最短路时限。

    前面几类动作停在本阶段截止，不能靠宽限吃掉后面的改约。一拍末尾的动作
    最多再给已经开始的那次最短路 0.10 秒。
    """
    if until < sweep_end - 0.20:
        return until
    wall = active_limit()
    late = until + _INFLIGHT_GRACE_S
    if wall is not None:
        late = min(late, wall)
    return late


def _score_deadline(until: float, sweep_end: float) -> float:
    """给已经交回来的候选评分。

    这一拍本身已经贴着本次调用的墙钟时，评分可以用掉终检预留，避免差几十毫秒
    就从可行变成「已到在线时限」。更早的拍仍只加固定的 0.10 秒。
    """
    late = _phase_path_deadline(until, sweep_end)
    wall = active_limit()
    if wall is not None and sweep_end >= wall - 0.25 and until >= sweep_end - 0.20:
        return wall
    return late


def _phase_deadline(
    started: float,
    deadline: float,
    fraction: float | None,
    window_end: float | None = None,
) -> float:
    bound = deadline if window_end is None else min(deadline, window_end)
    if fraction is None:
        return bound
    span = bound - started
    if span <= 0.0:
        return started
    return min(deadline, started + span * fraction)


def _plan_signature(plan: Plan) -> tuple:
    trucks = []
    for truck in plan.trucks:
        stops = tuple((stop.customer_id, bool(stop.ground)) for stop in truck.stops)
        sorties = tuple(
            (
                sortie.drone_slot,
                tuple(sortie.customers),
                sortie.launch_leg,
                sortie.launch_arc,
                round(float(sortie.launch_mileage), 3),
                sortie.recovery_index,
                bool(sortie.swap_before),
            )
            for sortie in truck.sorties
        )
        waits = tuple(sorted((int(index), round(float(extra), 3)) for index, extra in truck.waits.items()))
        bans = tuple(
            sorted(
                (int(leg), tuple(arcs))
                for leg, arcs in (getattr(truck, "leg_bans", None) or {}).items()
            )
        )
        orders = tuple(
            (index, tuple(getattr(stop, "_recovery_order", None) or ()))
            for index, stop in enumerate(truck.stops)
            if getattr(stop, "_recovery_order", None)
        )
        trucks.append((truck.truck_id, stops, sorties, waits, bans, orders))
    return tuple(trucks)


def _append_note(previous: str, extra: str) -> str:
    if not extra:
        return previous
    if not previous:
        return extra
    parts = previous.split("；")
    if extra in parts:
        return previous
    return previous + "；" + extra


def _operator_kind_from_note(note: str) -> str:
    labels = (
        ("调整同车", "reorder"),
        ("改约接机", "move_recovery"),
        ("改尚未执行", "reroute"),
        ("重选连续放飞", "relaunch"),
        ("本站等待", "wait"),
    )
    last_at = -1
    last_kind = "relaunch"
    for label, kind in labels:
        found = (note or "").rfind(label)
        if found >= last_at and found >= 0:
            last_at = found
            last_kind = kind
    return last_kind


def _launch_map(result: SimResult | None) -> dict:
    if result is None:
        return {}
    return {
        (item["truck_id"], tuple(item["customers"])): (item["arc"], item["mileage"])
        for item in result.launches
    }


def _iter_local_repairs(
    plan: Plan,
    source: SimResult,
    world: World,
    events,
    t_now: float,
    speed: SpeedModel,
    until: float,
    kinds: tuple[str, ...] | None = None,
    path_deadline: float | None = None,
):
    """逐个产生 `plan` 上的合法局部修复。

    只有本文方法自己的五类动作：本站等待、重选放飞里程、改尚未执行路段、
    改约接机点、同车两机回收顺序。不产生交换、逆序或追加这类通用邻域。
    """
    allowed = set(kinds) if kinds is not None else set(_LOCAL_KINDS)
    route_deadline = until if path_deadline is None else path_deadline
    future_stops = {
        (tr.truck_id, tr.stop_index)
        for tr in source.traces
        if tr.kind == "customer" and tr.stop_index is not None and tr.departure_s + 1e-6 >= t_now
    }
    future_launches = {
        (item["truck_id"], tuple(item["customers"]))
        for item in source.launches
        if item["t_sep"] + 1e-6 >= t_now
    }

    def expired() -> bool:
        return time.perf_counter() > until

    if "wait" in allowed and not expired():
        trace_of = {
            (tr.truck_id, tr.stop_index): tr
            for tr in source.traces
            if tr.kind == "customer" and tr.stop_index is not None
        }

        def _wait_priority(key: tuple) -> tuple:
            tr = trace_of.get(key)
            bad = 1
            if tr is not None:
                if any(float(w["U"]) - float(w["r"]) < -1e-6 for w in tr.window):
                    bad = 0
                elif tr.energy_margin_kwh is not None and tr.energy_margin_kwh < -1e-9:
                    bad = 0
            return (bad, tr.arrival_s if tr is not None else float("inf"))

        for truck_id, stop_index in sorted(future_stops, key=_wait_priority):
            for extra in (30.0, 60.0, min(120.0, world.params.extra_dwell_s)):
                if expired():
                    return
                trial = deepcopy(plan)
                target = _truck(trial, truck_id)
                target.waits[stop_index] = target.waits.get(stop_index, 0.0) + extra
                yield ("wait", trial, "本站等待")

    if "relaunch" in allowed and not expired():
        for truck in plan.trucks:
            for sortie in truck.sorties:
                if (truck.truck_id, tuple(sortie.customers)) not in future_launches and source.launches:
                    continue
                if expired():
                    return
                try:
                    # 最短路只许用到本阶段结束。到时结束这一类动作，后面的改约接机仍要试。
                    options = list(_launch_options(world, truck, sortie, speed, route_deadline))
                except DeadlineExceeded:
                    return
                for arc_id, mileage in options:
                    if expired():
                        return
                    trial = deepcopy(plan)
                    edited = _sortie(trial, truck.truck_id, sortie)
                    if edited is None:
                        continue
                    edited.launch_arc = arc_id
                    edited.launch_mileage = mileage
                    yield ("relaunch", trial, "重选连续放飞里程")

    if "reroute" in allowed and not expired():
        hot = _active_event_arcs(events, t_now)
        if hot:
            for truck in plan.trucks:
                started_legs = _legs_started(source, truck.truck_id, t_now)
                for leg in range(len(truck.stops) + 1):
                    if leg in started_legs or expired():
                        continue
                    trial = deepcopy(plan)
                    target = _truck(trial, truck.truck_id)
                    stored = dict(getattr(target, "leg_bans", None) or {})
                    stored[leg] = tuple(sorted(set(stored.get(leg, ())) | set(hot)))
                    target.leg_bans = stored
                    yield ("reroute", trial, "改尚未执行路段的路径")

    if "move_recovery" in allowed and not expired():
        from .construct import _rebind_sorties

        for truck in plan.trucks:
            if expired() or truck_entered_depot(source, truck.truck_id, t_now):
                continue
            open_index = first_open_stop_index(truck, source, t_now)
            for sortie in list(truck.sorties):
                if recovery_already_done(source, truck, sortie, t_now):
                    continue
                launched = not (
                    (truck.truck_id, tuple(sortie.customers)) in future_launches or not source.launches
                )
                min_index = open_index if launched or open_index > sortie.launch_leg else sortie.launch_leg
                targets = iter_recovery_targets(truck, world, min_index=min_index, allow_insert=True)
                for target in targets:
                    if expired():
                        return
                    if target.kind == "existing" and target.index == sortie.recovery_index:
                        continue
                    try:
                        trial = apply_recovery(
                            plan,
                            truck.truck_id,
                            sortie,
                            target,
                            world,
                            _rebind_sorties,
                            speed,
                            route_deadline,
                            keep_launch=launched,
                        )
                    except DeadlineExceeded:
                        return
                    if trial is None:
                        continue
                    yield ("move_recovery", trial, "改约接机点")

    if "reorder" in allowed and not expired():
        for truck in plan.trucks:
            for index, stop in enumerate(truck.stops):
                slots = [s.drone_slot for s in truck.sorties if s.recovery_index == index]
                if len(slots) < 2 or expired():
                    continue
                trial = deepcopy(plan)
                target_stop = _truck(trial, truck.truck_id).stops[index]
                target_stop._recovery_order = list(reversed(slots))  # type: ignore[attr-defined]
                yield ("reorder", trial, "调整同车两机回收顺序")


def _score_local(
    trial: Plan,
    world: World,
    speed: SpeedModel,
    until: float,
    deadline: float,
    seen: set,
    base_launch: dict,
    t_now: float,
    origin_plan: Plan | None = None,
    origin_result: SimResult | None = None,
    sweep_end: float | None = None,
) -> tuple[str, SimResult | None]:
    signature = _plan_signature(trial)
    if signature in seen:
        return "skip", None
    if origin_plan is not None and not _midshift_legal(origin_plan, trial, world, origin_result, t_now):
        seen.add(signature)
        return "skip", None
    seen.add(signature)
    try:
        # 阶段截止已经拦住了下一次候选。贴着墙钟的这一次评分可以用终检预留。
        bound = until if sweep_end is None else sweep_end
        scored = simulate(trial, world, speed, deadline=_score_deadline(until, bound))
    except DeadlineExceeded:
        # 这次没评完。更长的连续时限还要能再试，不能当成已经否决。
        seen.discard(signature)
        if time.perf_counter() >= deadline - 1e-9:
            return "hard", None
        return "phase", None
    if _rewrote_past_launch(scored, base_launch, t_now):
        return "skip", None
    return "ok", scored


def _layer_instruction(best, plan: Plan, base: SimResult, started: float, t_now: float) -> Instruction:
    elapsed = time.perf_counter() - started
    if best is None:
        return Instruction("layer1_failed", "本文在线方法-第一层", plan, base, elapsed, "第一层没有找到可行修复")
    _, chosen, scored, kind, note = best
    if _is_good(scored, t_now):
        return Instruction(kind, "本文在线方法-第一层", chosen, scored, elapsed, note)
    return Instruction(
        "layer1_failed", "本文在线方法-第一层", chosen, scored, elapsed,
        "第一层只有仍不够的可行修复：" + note,
    )


def _improve_incumbent(
    plan: Plan,
    result: SimResult,
    kind: str,
    note: str,
    world: World,
    events,
    t_now: float,
    deadline: float,
    seen: set | None = None,
    origin_plan: Plan | None = None,
    origin_result: SimResult | None = None,
    started: float | None = None,
    schedule: str = "period",
) -> Instruction:
    """在现任方案上继续组合局部动作，直到时限或一整轮都没有 `_rank` 改进。"""
    started = time.perf_counter() if started is None else started
    seen = set() if seen is None else seen
    seen.add(_plan_signature(plan))
    origin_plan = plan if origin_plan is None else origin_plan
    origin_result = result if origin_result is None else origin_result
    speed = SpeedModel(world.params, events, t_now)
    base_launch = _launch_map(origin_result)
    current_plan = plan
    current_result = result
    current_kind = kind if kind in _LOCAL_KINDS else "layer1_failed"
    current_note = note or ""
    current_key = _rank(result, plan, t_now)
    hard = False
    period = _fixed_period(world.params)
    absolute = schedule == "absolute"
    while not hard and time.perf_counter() < deadline - 0.005:
        sweep_start = started if absolute else time.perf_counter()
        window_end = deadline if absolute else min(deadline, time.perf_counter() + period)
        if window_end <= time.perf_counter() + 0.005:
            break
        improved = False
        hit_end = False
        for kind_name, fraction in _PHASES:
            if hard:
                break
            until = _phase_deadline(sweep_start, deadline, fraction, None if absolute else window_end)
            if time.perf_counter() >= until:
                # 绝对时限下，已经过去的阶段跳过，后面的改约仍用预实验那一段连续时间。
                hit_end = not absolute
                continue
            best_move = None
            flight = _phase_path_deadline(until, window_end)
            spilled = False
            for move_kind, trial, move_note in _iter_local_repairs(
                current_plan, current_result, world, events, t_now, speed, until,
                kinds=(kind_name,), path_deadline=flight,
            ):
                now = time.perf_counter()
                if now >= flight or (spilled and now >= until):
                    hit_end = True
                    break
                if now >= until:
                    spilled = True
                status, scored = _score_local(
                    trial, world, speed, until, deadline, seen, base_launch, t_now,
                    origin_plan, origin_result, sweep_end=window_end,
                )
                if status == "hard":
                    hard = True
                    break
                if status == "phase":
                    hit_end = True
                    break
                if status != "ok" or scored is None:
                    if spilled:
                        hit_end = True
                        break
                    continue
                key = _rank(scored, trial, t_now)
                if best_move is None or key < best_move[0]:
                    best_move = (key, trial, scored, move_kind, move_note)
                if spilled:
                    hit_end = True
                    break
            if best_move is not None and best_move[0] < current_key:
                current_key, current_plan, current_result, current_kind, move_note = best_move
                current_note = _append_note(current_note, move_note)
                improved = True
        if absolute or hard or time.perf_counter() >= deadline - 0.005:
            break
        if improved:
            continue
        # 这一拍被时限截断且时间确实往前走了，才进入下一拍。瞬时空转则停，避免死循环。
        if hit_end and time.perf_counter() > sweep_start + 1e-4:
            continue
        break
    if current_kind not in _LOCAL_KINDS and _is_good(current_result, t_now) and current_plan is not origin_plan:
        current_kind = _operator_kind_from_note(current_note)
    return Instruction(
        current_kind,
        "本文在线方法-第一层",
        current_plan,
        current_result,
        time.perf_counter() - started,
        current_note,
    )


def layer1(
    plan: Plan,
    world: World,
    events: tuple[SpeedEvent, ...],
    t_now: float,
    budget_s: float,
    deadline: float | None = None,
    compose: bool = True,
    known_base: SimResult | None = None,
) -> Instruction:
    """局部修复，不是完整重搜。

    用户选定规则：整班重算后仍可行，且尚未完成的接机窗口、电量都够，就保持原计划；
    只有接机窗口不够、电量不够或整班不可行时才修复。偏紧但余量为正不提前修。
    第一遍仍从原计划分别尝试五类动作，并用分阶段时限保护后面的动作。
    `compose` 为真时，若终检时限前还有时间，再把已找到的修复当作现任方案继续组合。
    """
    started = time.perf_counter()
    layer_deadline = started + budget_s
    if deadline is not None:
        layer_deadline = min(layer_deadline, deadline)
    deadline = layer_deadline
    speed = SpeedModel(world.params, events, t_now)
    if known_base is not None:
        base = known_base
    else:
        try:
            base = simulate(plan, world, speed, deadline=deadline)
        except DeadlineExceeded:
            return Instruction("layer1_failed", "本文在线方法-第一层", plan, None, time.perf_counter() - started, "已到在线时限")
    if not assess_safety(base, t_now).needs_repair:
        return Instruction("maintain", "本文在线方法-第一层", plan, base, time.perf_counter() - started, "重算后仍可行，接机窗口和电量都够")
    seen: set = {_plan_signature(plan)}
    base_launch = _launch_map(base)
    best_feas = None
    best_any = None
    hard = False
    # 只走一拍。更长的预算由调用方用剩余时间重复组合，避免 5 秒把等待拉成 1.35 秒、
    # 从而赶不上 3 秒已经在后面动作里找到的修复。
    window_end = min(deadline, started + _fixed_period(world.params))
    try:
        for kind_name, fraction in _PHASES:
            if hard:
                break
            until = _phase_deadline(started, deadline, fraction, window_end)
            if time.perf_counter() > until:
                continue
            flight = _phase_path_deadline(until, window_end)
            spilled = False
            for move_kind, trial, note in _iter_local_repairs(
                plan, base, world, events, t_now, speed, until, kinds=(kind_name,),
                path_deadline=flight,
            ):
                now = time.perf_counter()
                if now >= flight or (spilled and now >= until):
                    break
                if now >= until:
                    spilled = True
                status, scored = _score_local(
                    trial, world, speed, until, deadline, seen, base_launch, t_now,
                    sweep_end=window_end,
                )
                if status == "hard":
                    hard = True
                    break
                if status == "phase":
                    break
                if status != "ok" or scored is None:
                    if spilled:
                        break
                    continue
                key = _rank(scored, trial, t_now)
                if best_any is None or key < best_any[0]:
                    best_any = (key, trial, scored, move_kind, note)
                if scored.feasible and (best_feas is None or key < best_feas[0]):
                    best_feas = (key, trial, scored, move_kind, note)
                if spilled:
                    break
    except DeadlineExceeded:
        hard = True
    instr = _layer_instruction(best_feas, plan, base, started, t_now)
    if best_feas is not None:
        seed = best_feas
    elif best_any is not None and best_any[0] < _rank(base, plan, t_now):
        seed = best_any
    else:
        seed = None
    instr._seen = seen  # type: ignore[attr-defined]
    instr._seed_plan = seed[1] if seed is not None else plan  # type: ignore[attr-defined]
    instr._seed_result = seed[2] if seed is not None else base  # type: ignore[attr-defined]
    instr._seed_kind = seed[3] if seed is not None else instr.kind  # type: ignore[attr-defined]
    instr._seed_note = seed[4] if seed is not None else instr.note  # type: ignore[attr-defined]
    if (
        not compose
        or hard
        or instr.kind == "maintain"
        or instr.result is None
        or time.perf_counter() >= deadline - 0.005
    ):
        return instr
    improved = _improve_incumbent(
        instr._seed_plan,  # type: ignore[attr-defined]
        instr._seed_result,  # type: ignore[attr-defined]
        instr._seed_kind,  # type: ignore[attr-defined]
        instr._seed_note,  # type: ignore[attr-defined]
        world,
        events,
        t_now,
        deadline,
        seen=seen,
        origin_plan=plan,
        origin_result=base,
        started=started,
    )
    improved._seen = seen  # type: ignore[attr-defined]
    if improved.result is None or not improved.result.feasible:
        return instr
    if best_feas is not None and not (_rank(improved.result, improved.plan, t_now) < best_feas[0]):
        return instr
    improved_note = improved.note or ""
    if _is_good(improved.result, t_now) and improved.plan is not plan:
        if improved.kind not in _LOCAL_KINDS:
            improved.kind = _operator_kind_from_note(improved_note)
        return improved
    return Instruction(
        "layer1_failed",
        "本文在线方法-第一层",
        improved.plan,
        improved.result,
        time.perf_counter() - started,
        "第一层只有仍不够的可行修复：" + improved_note,
    )


def _legs_started(result: SimResult, truck_id: int, t_now: float) -> set[int]:
    started = set()
    for tv in result.traversals:
        if tv.truck_id == truck_id and tv.t_enter_s < t_now - 1e-6:
            started.add(tv.leg)
    return started


def _beam_partial_key(scored: SimResult, trial: Plan) -> tuple:
    """束内排序：费用优先，费用相同时留下更多空运客户。可行性留给完整解的 `_rank`。"""
    return (round(scored.cost, 6), -drone_customer_count(trial))


def _customer_is_aerial(truck: TruckRoute, cid: int) -> bool:
    return any(cid in sortie.customers for sortie in truck.sorties)


def beam_search(
    plan: Plan,
    world: World,
    events,
    t_now: float,
    budget_s: float,
    k: int,
    affected_ids: list[int] | None = None,
    deadline: float | None = None,
) -> Instruction:
    """按层扩展，每层只保留最好的 K 个部分解。只改受影响车辆尚未执行的剩余任务。

    从传入的现任方案起步，完整候选按 `_rank` 保留最好，不在第一条可行处停下。
    正在驶往的下一地面客户仍只保留地面前往；已经合法空运的客户不会为了先找到
    一个可行解就被改成地面。到时返回至今最好的方案。
    """
    started = time.perf_counter()
    wall = started + budget_s if deadline is None else min(deadline, started + budget_s)
    speed = SpeedModel(world.params, events, t_now)
    try:
        base = simulate(plan, world, speed, deadline=wall)
    except DeadlineExceeded:
        return Instruction("infeasible", "本文在线方法-束搜索", plan, None, time.perf_counter() - started, "时限")
    base_launch = _launch_map(base)
    ids = list(affected_ids) if affected_ids else infer_affected(base, world)[0]
    if not ids:
        return Instruction("infeasible", "本文在线方法-束搜索", plan, base, time.perf_counter() - started, "没有受影响车辆")
    best_plan = plan
    best_result = base
    best_key = _rank(base, plan, t_now)
    current = plan
    current_result = base
    try:
        for truck_id in ids:
            check_deadline(wall)
            truck_plan = current
            truck_result = current_result
            truck_key = _rank(current_result, current, t_now)
            truck = _truck(current, truck_id)
            fixed, pending, kept_sorties = _split_remaining(truck, current_result, t_now)
            limit = min(4, len(pending))
            beam: list[tuple[tuple, list[tuple]]] = [(_beam_partial_key(current_result, current), [])]
            for depth in range(limit):
                check_deadline(wall)
                cand: list[tuple[tuple, list[tuple]]] = []
                for _, choices in beam:
                    cid = pending[depth]
                    # 卡车正在驶往的下一地面客户先不改成空运。空运客户保留无人机选项，
                    # 只有完整解的 `_rank` 判定地面服务确实更好（或否则不可行）时才改。
                    if depth == 0 and t_now > 0 and not _customer_is_aerial(truck, cid):
                        options = [("ground", cid)]
                    else:
                        options = list(_choices(world, cid))
                    for choice in options:
                        check_deadline(wall)
                        trial_choices = choices + [choice]
                        trial = _materialize(current, world, truck_id, fixed, pending, trial_choices, kept_sorties)
                        scored = simulate(trial, world, speed, deadline=wall)
                        if _rewrote_past_launch(scored, base_launch, t_now):
                            continue
                        if depth == limit - 1 and scored.feasible:
                            key = _rank(scored, trial, t_now)
                            if key < truck_key:
                                truck_plan, truck_result, truck_key = trial, scored, key
                            if key < best_key:
                                best_plan, best_result, best_key = trial, scored, key
                        cand.append((_beam_partial_key(scored, trial), trial_choices))
                if not cand:
                    break
                cand.sort(key=lambda item: item[0])
                beam = cand[:k]
            current, current_result = truck_plan, truck_result
    except DeadlineExceeded:
        pass
    if best_result is not None and best_result.feasible and best_plan is not plan and _rank(best_result, best_plan, t_now) < _rank(base, plan, t_now):
        return Instruction("beam", "本文在线方法-束搜索", best_plan, best_result, time.perf_counter() - started, f"K={k}")
    return Instruction("infeasible", "本文在线方法-束搜索", plan, base, time.perf_counter() - started)


def fast_alns(
    plan: Plan,
    world: World,
    events,
    t_now: float,
    budget_s: float,
    seed: int | None = None,
    affected_ids: list[int] | None = None,
    critical_stops: list[tuple] | None = None,
    reasons: list[str] | None = None,
    previous_etas: dict | None = None,
) -> Instruction:
    """对照：相同事件与相同 1/3/5 秒预算下的快速 ALNS。不是本文方法。

    按当前已可见的实现车速重算后，若整班仍可行且尚未完成的接机窗口、电量都够
    （与本文方法同一条零界：U−r < 0、电量余量 < 0，或 simulate 判不可行），就保持原计划。
    审视本身（事件可见或到站累计变化）不构成改计划的理由。

    需要修复时，在终检预留之前抽样邻域，直到预算用完。邻域是通用的交换、反转、
    并入航次，再加上与本文方法相同类别的途中动作：尚未离站的原站等待、未放飞航次的
    连续放飞里程、避开已可见事件弧的改路、改约到本车客户点（含已访问点的额外停靠）、
    同车两机回收顺序。不转单、不取消、不跨车、不改写已放飞航次的放飞弧和里程。

    接受规则与 `_rank` 相同：先恢复可行且窗口、电量都够，再费用，费用基本相同时
    保留更多合法空运客户。预算内一直保留最好的现任方案，包括仍可行的原计划；
    到时返回该方案，不把已经可行的方案丢掉再报不可行。
    """
    del critical_stops, reasons, previous_etas
    started = time.perf_counter()
    wall = started + budget_s
    params = world.params
    _, reserve_s = split_budget(budget_s, params.fast_verify_fraction, params.final_reserve_fraction)
    search_deadline = min(wall - reserve_s, started + max(0.01, budget_s - reserve_s))
    speed = SpeedModel(world.params, events, t_now)
    rng_seed = plan.seed if seed is None else int(seed)
    rng = random.Random(rng_seed + int(t_now))
    try:
        base = simulate(plan, world, speed, deadline=wall)
    except DeadlineExceeded:
        return Instruction("infeasible", "快速ALNS", plan, None, time.perf_counter() - started, "已到在线时限")
    if not assess_safety(base, t_now).needs_repair:
        checked = _final_check(plan, world, events, t_now, started, budget_s, reserve_s)
        result = checked if checked is not None and checked.feasible else base
        return Instruction(
            "maintain",
            "快速ALNS",
            plan,
            result,
            time.perf_counter() - started,
            "重算后仍可行，接机窗口和电量都够",
        )
    best_plan = plan
    best_result = base
    best_key = _rank(base, plan)
    current = plan
    current_result = base
    base_launch = {
        (item["truck_id"], tuple(item["customers"])): (item["arc"], item["mileage"])
        for item in base.launches
    }
    step = 0
    try:
        while True:
            check_deadline(search_deadline)
            # 偶数步从原计划扰动，奇数步从当前最好的可行方案扰动。
            # 这样第一次找到的可行邻域不会把更简单的原计划修复挤出搜索。
            if step % 2 == 0 or current is plan:
                source, source_result = plan, base
            else:
                source, source_result = current, current_result
            step += 1
            trial = _alns_move(
                source,
                world,
                rng,
                t_now,
                source_result,
                events,
                deadline=search_deadline,
                affected_ids=affected_ids,
            )
            if trial is source:
                continue
            try:
                scored = simulate(trial, world, speed, deadline=search_deadline)
            except DeadlineExceeded:
                break
            if _rewrote_past_launch(scored, base_launch, t_now) or _lost_past_launch(scored, base, t_now):
                continue
            key = _rank(scored, trial)
            # 不可行邻域不替换现任方案。原计划若仍可行，就留在现任里，直到出现严格更优的可行方案。
            if scored.feasible and key < best_key:
                best_plan, best_result, best_key = trial, scored, key
                current, current_result = trial, scored
    except DeadlineExceeded:
        pass
    return _finish_alns(
        best_plan, best_result, plan, base, world, events, t_now, started, budget_s, reserve_s,
    )


def wait_only(
    plan: Plan,
    world: World,
    events,
    t_now: float,
    budget_s: float,
    affected_ids: list[int] | None = None,
    critical_stops: list[tuple] | None = None,
    reasons: list[str] | None = None,
    previous_etas: dict | None = None,
) -> Instruction:
    """对照：只允许在原停靠点等待。同样受 1/3/5 秒预算约束，终检计入。"""
    started = time.perf_counter()
    wall = started + budget_s
    params = world.params
    _, reserve_s = split_budget(budget_s, params.fast_verify_fraction, params.final_reserve_fraction)
    search_deadline = min(wall - reserve_s, started + max(0.01, budget_s - reserve_s))
    speed = SpeedModel(world.params, events, t_now)
    try:
        base = simulate(plan, world, speed, deadline=wall)
        if base.feasible:
            checked = _final_check(plan, world, events, t_now, started, budget_s, reserve_s)
            if checked is not None and checked.feasible:
                return Instruction("maintain", "仅原站等待", plan, checked, time.perf_counter() - started)
            return Instruction("maintain", "仅原站等待", plan, base, time.perf_counter() - started)
        for truck in plan.trucks:
            for index, stop in enumerate(truck.stops):
                check_deadline(search_deadline)
                for extra in (30.0, 60.0, min(120.0, world.params.extra_dwell_s)):
                    check_deadline(search_deadline)
                    trial = deepcopy(plan)
                    _truck(trial, truck.truck_id).waits[index] = extra
                    scored = simulate(trial, world, speed, deadline=wall)
                    if scored.feasible:
                        checked = _final_check(trial, world, events, t_now, started, budget_s, reserve_s)
                        if checked is not None and checked.feasible:
                            return Instruction("wait_only", "仅原站等待", trial, checked, time.perf_counter() - started)
        return Instruction("infeasible", "仅原站等待", plan, base, time.perf_counter() - started)
    except DeadlineExceeded:
        return Instruction("infeasible", "仅原站等待", plan, None, time.perf_counter() - started, "已到在线时限")


def _final_check(plan, world, events, t_now, started, budget_s, reserve_s):
    wall = started + budget_s
    if time.perf_counter() > wall:
        return None
    del reserve_s
    try:
        return simulate(plan, world, SpeedModel(world.params, events, t_now), deadline=wall)
    except DeadlineExceeded:
        return None


def infer_affected(
    result: SimResult,
    world: World,
    reasons: list[str] | None = None,
    previous_etas: dict | None = None,
) -> tuple[list[int], list[tuple]]:
    """找出束搜索应当处理的受影响车辆和关键停靠。

    只看尚未完成接机的窗口余量 U−r < 0、电量余量 < 0，以及该车自身的硬约束违反。
    不再用离站余量 ≤ 30 秒或电量余量 ≤ 0.02 kWh 这类预警数把无关车辆拉进来，
    否则束搜索会改写没有出问题的车辆，把无人机客户改成地面送货。
    """
    del world, reasons
    trucks: set[int] = set()
    critical: list[tuple] = []
    for tr in result.traces:
        if tr.kind in {"depot_out", "depot_in"}:
            continue
        key = (tr.truck_id, tr.customer_id, tr.kind, tr.stop_index)
        bad = any(float(w["U"]) - float(w["r"]) < -1e-6 for w in tr.window)
        if tr.window and tr.energy_margin_kwh is not None and tr.energy_margin_kwh < -1e-9:
            bad = True
        if bad:
            trucks.add(tr.truck_id)
            critical.append(key)
    for tid, vs in (result.truck_violations or {}).items():
        if vs:
            trucks.add(tid)
            for tr in result.traces:
                if tr.truck_id == tid and tr.kind not in {"depot_out", "depot_in"}:
                    key = (tr.truck_id, tr.customer_id, tr.kind, tr.stop_index)
                    if key not in critical:
                        critical.append(key)
    if not result.feasible and not trucks:
        if previous_etas is not None:
            for tr in result.traces:
                key = (tr.truck_id, tr.customer_id, tr.kind, tr.stop_index)
                old = previous_etas.get(key)
                if old is not None and abs(tr.arrival_s - old) > 1e-9:
                    trucks.add(tr.truck_id)
        if not trucks:
            trucks.update(tr.truck_id for tr in result.traces)
    return sorted(trucks), critical


def _command_still_open(
    result: SimResult | None,
    t_now: float,
    critical_stops: list[tuple] | None = None,
    affected_ids: list[int] | None = None,
) -> bool:
    """第二层只在关键停靠的最晚发令时刻尚未过去时才进入。

    latest_command_s 按确定稿取到达第一个下游叉口的时刻（见 simulate._stamp_command_time）。
    """
    if result is None:
        return False
    traces = []
    if critical_stops:
        want = set(critical_stops)
        traces = [
            tr
            for tr in result.traces
            if (tr.truck_id, tr.customer_id, tr.kind, tr.stop_index) in want
            or (tr.truck_id, tr.customer_id, tr.kind) in want
        ]
    if not traces and affected_ids:
        traces = [tr for tr in result.traces if tr.truck_id in set(affected_ids) and tr.kind != "depot_in"]
    if not traces:
        traces = [tr for tr in result.traces if tr.kind != "depot_in"]
    live = [tr for tr in traces if tr.latest_command_s == tr.latest_command_s and tr.latest_command_s < float("inf")]
    if not live:
        return False
    return any(t_now <= tr.latest_command_s + 1e-6 for tr in live)


def _rewrote_past_launch(scored: SimResult, base_launch: dict, t_now: float) -> bool:
    for item in scored.launches:
        if item["t_sep"] + 1e-6 >= t_now:
            continue
        old = base_launch.get((item["truck_id"], tuple(item["customers"])))
        if old is None or old[0] != item["arc"] or abs(old[1] - item["mileage"]) > 1e-3:
            return True
    return False


def _lost_past_launch(scored: SimResult, base: SimResult, t_now: float) -> bool:
    """已放飞航次必须仍出现在重算结果里，不能把已经发生的分离从轨迹里抹掉。"""
    seen = {(item["truck_id"], tuple(item["customers"])) for item in scored.launches}
    for item in base.launches:
        if item["t_sep"] + 1e-6 >= t_now:
            continue
        if (item["truck_id"], tuple(item["customers"])) not in seen:
            return True
    return False


def _truck(plan: Plan, truck_id: int) -> TruckRoute:
    for truck in plan.trucks:
        if truck.truck_id == truck_id:
            return truck
    raise KeyError(truck_id)


def _sortie(plan: Plan, truck_id: int, prototype: Sortie) -> Sortie | None:
    truck = _truck(plan, truck_id)
    for sortie in truck.sorties:
        if sortie.customers == prototype.customers and sortie.drone_slot == prototype.drone_slot:
            return sortie
    return None


def _active_event_arcs(events, t_now: float) -> frozenset[int]:
    arcs = []
    for event in events:
        if event.t_start_s <= t_now + 1e-9:
            arcs.extend(event.arc_ids)
    return frozenset(arcs)


def _launch_options(
    world: World,
    truck: TruckRoute,
    sortie: Sortie,
    speed: SpeedModel,
    deadline: float | None = None,
):
    if sortie.launch_leg == 0:
        origin = world.depot_node
    else:
        origin = world.customers[truck.stops[sortie.launch_leg - 1].customer_id].node
    if sortie.launch_leg >= len(truck.stops):
        return
    dest = world.customers[truck.stops[sortie.launch_leg].customer_id].node
    path = shortest_path(world.network, origin, dest, 0.0, speed, deadline=deadline)
    if not path.ok:
        return
    ordered = []
    if sortie.launch_arc in path.arcs:
        ordered.append(sortie.launch_arc)
    ordered.extend(arc_id for arc_id in path.arcs if arc_id not in ordered)
    for arc_id in ordered[:3]:
        length = world.network.arcs[arc_id].length_m
        for ratio in (0.2, 0.45, 0.7, 0.9):
            yield arc_id, length * ratio


def _sortie_launched(sortie: Sortie, result: SimResult, t_now: float, truck_id: int) -> bool:
    for item in result.launches:
        if item["truck_id"] != truck_id:
            continue
        if tuple(item["customers"]) != tuple(sortie.customers):
            continue
        if item["t_sep"] <= t_now + 1e-6:
            return True
    return False


def _split_remaining(truck: TruckRoute, result: SimResult, t_now: float):
    departed = {
        tr.customer_id
        for tr in result.traces
        if tr.truck_id == truck.truck_id and tr.customer_id is not None and tr.departure_s <= t_now + 1e-6
    }
    fixed = [stop.customer_id for stop in truck.stops if stop.customer_id in departed and stop.ground]
    launched_sorties = [s for s in truck.sorties if _sortie_launched(s, result, t_now, truck.truck_id)]
    launched_customers = {c for s in launched_sorties for c in s.customers}
    pending = [cid for cid in truck.assigned_customers() if cid not in fixed and cid not in launched_customers]
    # 正在驶往的下一客户保持在待定序列的首位，束搜索不先把它换掉。
    next_customer = None
    for tr in result.traces:
        if tr.truck_id == truck.truck_id and tr.customer_id is not None and tr.arrival_s >= t_now and tr.customer_id in pending:
            next_customer = tr.customer_id
            break
    if next_customer is not None:
        pending = [next_customer] + [cid for cid in pending if cid != next_customer]
    return fixed, pending, launched_sorties


def _choices(world: World, cid: int, index: int | None = None):
    yield ("ground", cid)
    if world.mass(cid) <= world.params.drone_kg:
        yield ("drone", cid, 0)
        yield ("drone", cid, 1)
        yield ("drone_append", cid, 0)
        yield ("drone_append", cid, 1)


def _materialize(
    plan: Plan,
    world: World,
    truck_id: int,
    fixed: list[int],
    pending: list[int],
    choices: list[tuple],
    kept_sorties: list[Sortie] | None = None,
) -> Plan:
    trial = deepcopy(plan)
    truck = _truck(trial, truck_id)
    ground = list(fixed)
    sorties: list[Sortie] = [Sortie(s.drone_slot, list(s.customers), s.launch_leg, s.launch_arc, s.launch_mileage, s.recovery_index, s.swap_before) for s in (kept_sorties or [])]
    for choice in choices:
        if choice[0] == "ground":
            ground.append(choice[1])
        elif not ground:
            ground.append(choice[1])
        elif choice[0] == "drone_append":
            cid, slot = choice[1], choice[2]
            host = next((s for s in reversed(sorties) if s.drone_slot == slot and sum(world.mass(c) for c in s.customers) + world.mass(cid) <= world.params.drone_kg + 1e-9), None)
            if host is None:
                recovery = len(ground) - 1
                sorties.append(Sortie(slot, [cid], recovery, 0, 0.0, recovery, False))
            else:
                host.customers.append(cid)
        else:
            cid, slot = choice[1], choice[2]
            recovery = len(ground) - 1
            sorties.append(Sortie(slot, [cid], recovery, 0, 0.0, recovery, False))
    for cid in pending[len(choices):]:
        ground.append(cid)
    truck.stops = [Stop(cid, True) for cid in ground]
    kept = []
    speed = SpeedModel(world.params)
    # 已放飞航次保持原放飞弧和里程，只按新停靠表改写仍有效的接机下标。
    for sortie in sorties:
        already_launched = bool(kept_sorties) and any(
            tuple(s.customers) == tuple(sortie.customers) and s.launch_arc == sortie.launch_arc and s.launch_mileage == sortie.launch_mileage
            for s in kept_sorties
        )
        if already_launched:
            rec_ok = 0 <= sortie.recovery_index < len(truck.stops)
            if rec_ok:
                kept.append(sortie)
            continue
        if _bind_launch(world, truck, sortie, speed):
            kept.append(sortie)
        else:
            for cid in sortie.customers:
                if cid not in {st.customer_id for st in truck.stops}:
                    truck.stops.append(Stop(cid, True))
    truck.sorties = kept
    return trial


def _bind_launch(world: World, truck: TruckRoute, sortie: Sortie, speed: SpeedModel) -> bool:
    if not truck.stops or sortie.recovery_index >= len(truck.stops):
        return False
    origin = world.depot_node if sortie.launch_leg == 0 else world.customers[truck.stops[sortie.launch_leg - 1].customer_id].node
    dest = world.customers[truck.stops[sortie.recovery_index].customer_id].node
    path = shortest_path(world.network, origin, dest, 0.0, speed)
    if not path.ok or not path.arcs:
        return False
    arc_id = path.arcs[len(path.arcs) // 2]
    sortie.launch_arc = arc_id
    sortie.launch_mileage = world.network.arcs[arc_id].length_m * 0.5
    return True


def _remap_sorties_by_customer(sorties: list[Sortie], old_stops: list[Stop], new_stops: list[Stop]) -> list[Sortie] | None:
    updated: list[Sortie] = []
    for sortie in sorties:
        if not 0 <= sortie.recovery_index < len(old_stops):
            return None
        rec_cust = old_stops[sortie.recovery_index].customer_id
        options = [i for i, stop in enumerate(new_stops) if stop.customer_id == rec_cust]
        if not options:
            return None
        launch = max(0, sortie.launch_leg)
        later = [i for i in options if i >= launch]
        rec = later[-1] if later else options[-1]
        if launch > rec:
            return None
        updated.append(
            Sortie(
                sortie.drone_slot,
                list(sortie.customers),
                launch,
                sortie.launch_arc,
                sortie.launch_mileage,
                rec,
                sortie.swap_before,
            )
        )
    return updated


def _finish_alns(best_plan, best_result, plan, base, world, events, t_now, started, budget_s, reserve_s) -> Instruction:
    """到时或搜索结束后交付现任方案。可行现任方案不会被终检失败改写成不可行。"""
    if best_result is None or not best_result.feasible:
        return Instruction(
            "infeasible",
            "快速ALNS",
            plan,
            base,
            time.perf_counter() - started,
            "没有可行修复",
        )
    checked = _final_check(best_plan, world, events, t_now, started, budget_s, reserve_s)
    result = checked if checked is not None and checked.feasible else best_result
    kind = "maintain" if best_plan is plan else "fast_alns"
    note = "保持原计划" if best_plan is plan else "预算内按接受规则保留的最好方案"
    return Instruction(kind, "快速ALNS", best_plan, result, time.perf_counter() - started, note)


def _editable_trucks(plan: Plan, affected_ids: list[int] | None) -> list[TruckRoute]:
    if not affected_ids:
        return list(plan.trucks)
    chosen = [truck for truck in plan.trucks if truck.truck_id in set(affected_ids)]
    return chosen or list(plan.trucks)


def _future_stop_indices(truck: TruckRoute, result: SimResult | None, t_now: float) -> list[int]:
    if result is None:
        return list(range(len(truck.stops)))
    departed = set()
    for tr in result.traces:
        if tr.truck_id != truck.truck_id or tr.kind != "customer":
            continue
        if tr.departure_s <= t_now + 1e-6 and tr.stop_index is not None:
            departed.add(tr.stop_index)
    return [index for index in range(len(truck.stops)) if index not in departed]


def _swap_indexed_dict(mapping: dict, i: int, j: int) -> dict:
    updated = dict(mapping)
    first = updated.pop(i, None)
    second = updated.pop(j, None)
    if first is not None:
        updated[j] = first
    if second is not None:
        updated[i] = second
    return updated


def _reverse_indexed_dict(mapping: dict, start: int, stop: int) -> dict:
    updated = dict(mapping)
    keys = list(range(start, stop))
    values = [updated.get(key) for key in keys]
    for key in keys:
        updated.pop(key, None)
    for key, value in zip(keys, reversed(values)):
        if value is not None:
            updated[key] = value
    return updated


def _restore_launched_and_remap(truck: TruckRoute, old_stops: list[Stop], result: SimResult | None, t_now: float) -> bool:
    remapped = _remap_sorties_by_customer(truck.sorties, old_stops, truck.stops)
    if remapped is None:
        return False
    fixed = []
    for new, old in zip(remapped, truck.sorties):
        if result is not None and _sortie_launched(old, result, t_now, truck.truck_id):
            fixed.append(
                Sortie(
                    old.drone_slot,
                    list(old.customers),
                    old.launch_leg,
                    old.launch_arc,
                    old.launch_mileage,
                    new.recovery_index,
                    old.swap_before,
                )
            )
        else:
            fixed.append(new)
    truck.sorties = fixed
    return True


def _midshift_legal(before: Plan, after: Plan, world: World, result: SimResult | None, t_now: float) -> bool:
    """途中硬约束：不转单、不取消、不跨车、接机仍在本车客户点、已放飞航次的放飞不变。"""
    if len(before.trucks) != len(after.trucks):
        return False
    if set(after.all_customers()) != set(before.all_customers()):
        return False
    if len(after.all_customers()) != len(before.all_customers()):
        return False
    before_sorties = sum(len(truck.sorties) for truck in before.trucks)
    after_sorties = sum(len(truck.sorties) for truck in after.trucks)
    if before_sorties and after_sorties == 0:
        return False
    for old, new in zip(before.trucks, after.trucks):
        if old.truck_id != new.truck_id:
            return False
        if set(old.assigned_customers()) != set(new.assigned_customers()):
            return False
        owned = set(new.assigned_customers())
        for sortie in new.sorties:
            if not 0 <= sortie.recovery_index < len(new.stops):
                return False
            cid = new.stops[sortie.recovery_index].customer_id
            if cid not in world.customers or cid not in owned:
                return False
        if result is None:
            continue
        used: set[int] = set()
        for sortie in old.sorties:
            if not _sortie_launched(sortie, result, t_now, old.truck_id):
                continue
            match = None
            for index, cand in enumerate(new.sorties):
                if index in used:
                    continue
                if cand.drone_slot == sortie.drone_slot and list(cand.customers) == list(sortie.customers):
                    match = cand
                    used.add(index)
                    break
            if match is None:
                return False
            if match.launch_arc != sortie.launch_arc or abs(match.launch_mileage - sortie.launch_mileage) > 1e-3:
                return False
    return True


def _alns_swap(plan, world, rng, t_now, result, events, speed, deadline, affected_ids):
    del world, events, speed, deadline
    options = []
    for truck in _editable_trucks(plan, affected_ids):
        future = _future_stop_indices(truck, result, t_now)
        if len(future) >= 2:
            options.append((truck.truck_id, future))
    if not options:
        return None
    truck_id, future = rng.choice(options)
    i, j = rng.sample(future, 2)
    trial = deepcopy(plan)
    truck = _truck(trial, truck_id)
    old_stops = list(truck.stops)
    truck.stops[i], truck.stops[j] = truck.stops[j], truck.stops[i]
    truck.waits = _swap_indexed_dict(truck.waits, i, j)
    if not _restore_launched_and_remap(truck, old_stops, result, t_now):
        return None
    return trial


def _alns_reverse(plan, world, rng, t_now, result, events, speed, deadline, affected_ids):
    del world, events, speed, deadline
    options = []
    for truck in _editable_trucks(plan, affected_ids):
        future = _future_stop_indices(truck, result, t_now)
        if len(future) >= 3:
            options.append((truck.truck_id, future))
    if not options:
        return None
    truck_id, future = rng.choice(options)
    future_set = set(future)
    a, b = sorted(rng.sample(future, 2))
    if b - a < 2 or any(index not in future_set for index in range(a, b)):
        return None
    trial = deepcopy(plan)
    truck = _truck(trial, truck_id)
    old_stops = list(truck.stops)
    truck.stops[a:b] = list(reversed(truck.stops[a:b]))
    truck.waits = _reverse_indexed_dict(truck.waits, a, b)
    if not _restore_launched_and_remap(truck, old_stops, result, t_now):
        return None
    return trial


def _alns_append(plan, world, rng, t_now, result, events, speed, deadline, affected_ids):
    del events
    from .construct import _append_at

    choices = []
    for truck in _editable_trucks(plan, affected_ids):
        future = set(_future_stop_indices(truck, result, t_now))
        hosts = [
            sortie
            for sortie in truck.sorties
            if result is None or not _sortie_launched(sortie, result, t_now, truck.truck_id)
        ]
        if not hosts:
            continue
        for index in future:
            stop = truck.stops[index]
            if not stop.ground:
                continue
            mass = world.mass(stop.customer_id)
            if mass > world.params.drone_kg + 1e-9:
                continue
            for host in hosts:
                if sum(world.mass(c) for c in host.customers) + mass <= world.params.drone_kg + 1e-9:
                    choices.append((truck, index, host))
    if not choices:
        return None
    truck, index, host = rng.choice(choices)
    return _append_at(plan, truck, index, host, world, speed, deadline, rng)


def _alns_wait(plan, world, rng, t_now, result, events, speed, deadline, affected_ids):
    del events, speed, deadline
    extras = (30.0, 60.0, min(120.0, world.params.extra_dwell_s))
    options = []
    for truck in _editable_trucks(plan, affected_ids):
        for index in _future_stop_indices(truck, result, t_now):
            current = float(truck.waits.get(index, 0.0))
            for extra in extras:
                if abs(current - extra) > 1e-6:
                    options.append((truck.truck_id, index, extra))
    if not options:
        return None
    truck_id, index, extra = rng.choice(options)
    trial = deepcopy(plan)
    _truck(trial, truck_id).waits[index] = extra
    return trial


def _alns_relaunch(plan, world, rng, t_now, result, events, speed, deadline, affected_ids):
    del events
    options = []
    for truck in _editable_trucks(plan, affected_ids):
        for sortie in truck.sorties:
            if result is not None and _sortie_launched(sortie, result, t_now, truck.truck_id):
                continue
            for arc_id, mileage in _launch_options(world, truck, sortie, speed, deadline):
                if arc_id == sortie.launch_arc and abs(mileage - sortie.launch_mileage) <= 1e-3:
                    continue
                options.append((truck.truck_id, sortie, arc_id, mileage))
    if not options:
        return None
    truck_id, prototype, arc_id, mileage = rng.choice(options)
    trial = deepcopy(plan)
    edited = _sortie(trial, truck_id, prototype)
    if edited is None:
        return None
    edited.launch_arc = arc_id
    edited.launch_mileage = mileage
    return trial


def _alns_reroute(plan, world, rng, t_now, result, events, speed, deadline, affected_ids):
    del world, speed, deadline
    hot = _active_event_arcs(events, t_now)
    if not hot:
        return None
    options = []
    for truck in _editable_trucks(plan, affected_ids):
        started = _legs_started(result, truck.truck_id, t_now) if result is not None else set()
        stored = getattr(truck, "leg_bans", None) or {}
        for leg in range(len(truck.stops) + 1):
            if leg in started:
                continue
            if set(hot) <= set(stored.get(leg, ())):
                continue
            options.append((truck.truck_id, leg))
    if not options:
        return None
    truck_id, leg = rng.choice(options)
    trial = deepcopy(plan)
    target = _truck(trial, truck_id)
    stored = dict(getattr(target, "leg_bans", None) or {})
    stored[leg] = tuple(sorted(set(stored.get(leg, ())) | set(hot)))
    target.leg_bans = stored
    return trial


def _alns_retarget(plan, world, rng, t_now, result, events, speed, deadline, affected_ids):
    del events
    from .construct import _rebind_sorties

    options = []
    for truck in _editable_trucks(plan, affected_ids):
        if result is not None and truck_entered_depot(result, truck.truck_id, t_now):
            continue
        open_index = first_open_stop_index(truck, result, t_now)
        for sortie in truck.sorties:
            if result is not None and recovery_already_done(result, truck, sortie, t_now):
                continue
            launched = result is not None and _sortie_launched(sortie, result, t_now, truck.truck_id)
            min_index = open_index if launched or open_index > sortie.launch_leg else sortie.launch_leg
            for target in iter_recovery_targets(truck, world, min_index=min_index, allow_insert=True):
                if target.kind == "existing" and target.index == sortie.recovery_index:
                    continue
                options.append((truck.truck_id, sortie, target, launched))
    if not options:
        return None
    truck_id, prototype, target, launched = rng.choice(options)
    return apply_recovery(
        plan,
        truck_id,
        prototype,
        target,
        world,
        _rebind_sorties,
        speed,
        deadline,
        keep_launch=launched,
    )


def _alns_reorder(plan, world, rng, t_now, result, events, speed, deadline, affected_ids):
    del world, events, speed, deadline
    options = []
    for truck in _editable_trucks(plan, affected_ids):
        future = set(_future_stop_indices(truck, result, t_now))
        for index, stop in enumerate(truck.stops):
            if index not in future:
                continue
            slots = [sortie.drone_slot for sortie in truck.sorties if sortie.recovery_index == index]
            if len(set(slots)) < 2:
                continue
            forward = list(slots)
            backward = list(reversed(slots))
            current = list(getattr(stop, "_recovery_order", None) or forward)
            desired = backward if current == forward else forward
            if desired == current:
                continue
            options.append((truck.truck_id, index, desired))
    if not options:
        return None
    truck_id, index, order = rng.choice(options)
    trial = deepcopy(plan)
    _truck(trial, truck_id).stops[index]._recovery_order = order
    return trial


def _alns_move(
    plan: Plan,
    world: World,
    rng,
    t_now: float,
    result: SimResult | None = None,
    events=(),
    deadline: float | None = None,
    affected_ids: list[int] | None = None,
) -> Plan:
    """同一辆车的尚未执行任务上抽一个邻域动作。失败时返回原计划对象，不转单、不取消客户。"""
    speed = SpeedModel(world.params, tuple(events) if events else (), t_now)
    operators = [
        _alns_swap,
        _alns_reverse,
        _alns_append,
        _alns_wait,
        _alns_relaunch,
        _alns_reroute,
        _alns_retarget,
        _alns_reorder,
    ]
    rng.shuffle(operators)
    for op in operators:
        trial = op(plan, world, rng, t_now, result, events, speed, deadline, affected_ids)
        if trial is None:
            continue
        if not _midshift_legal(plan, trial, world, result, t_now):
            continue
        trial.method = "快速ALNS"
        return trial
    return plan
