"""事件驱动的在线重排。

本文方法先做第一层局部修复；修不好且还没到最晚发令时刻，才做限时束搜索。
快速 ALNS 和仅原站等待是对照，不是本文方法。终检计入在线预算。
"""

from __future__ import annotations

import random
import time
from copy import deepcopy
from dataclasses import dataclass

from .deadline import DeadlineExceeded, check_deadline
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
    修复由轻到重：本站等待、重选放飞里程、改尚未执行路段的路径、改约接机点；
    第一层修不好且未过最晚发令时刻，再做限时束搜索 K=8。
    """
    started = time.perf_counter()
    wall = started + budget_s
    params = world.params
    fast_s, reserve_s = split_budget(budget_s, params.fast_verify_fraction, params.final_reserve_fraction)
    try:
        base = simulate(plan, world, SpeedModel(params, events, t_now), deadline=wall)
        if not assess_safety(base, t_now).needs_repair:
            return Instruction("maintain", "本文在线方法", plan, base, time.perf_counter() - started, "重算后仍可行，接机窗口和电量都够")
        pool: list[Instruction] = []
        # 第一层可以用到终检预留之前的全部时间；束搜索用第一层剩下的时间。
        del fast_s
        layer = layer1(plan, world, events, t_now, max(0.05, budget_s - reserve_s), deadline=wall - reserve_s)
        if layer.kind != "maintain" and layer.result is not None and layer.plan is not plan:
            pool.append(layer)
        if layer.kind not in {"maintain", "layer1_failed"} and _is_good(layer.result, t_now):
            checked = _final_check(layer.plan, world, events, t_now, started, budget_s, reserve_s)
            if _is_good(checked, t_now):
                layer.result = checked
                layer.elapsed_s = time.perf_counter() - started
                layer.method = "本文在线方法"
                return layer
            if _is_good(layer.result, t_now):
                layer.elapsed_s = time.perf_counter() - started
                layer.method = "本文在线方法"
                return layer
        remaining = wall - reserve_s - time.perf_counter()
        ids = affected_ids
        crit = critical_stops
        if ids is None:
            ids, crit = infer_affected(base, world, reasons, previous_etas)
        if remaining > 0.01 and _command_still_open(base, t_now, crit, ids):
            beamed = beam_search(
                plan, world, events, t_now, remaining, beam_k or params.beam_k,
                affected_ids=ids, deadline=wall - reserve_s,
            )
            if beamed.result is not None and beamed.plan is not plan:
                pool.append(beamed)
            if _is_good(beamed.result, t_now):
                checked = _final_check(beamed.plan, world, events, t_now, started, budget_s, reserve_s)
                if _is_good(checked, t_now):
                    beamed.result = checked
                beamed.elapsed_s = time.perf_counter() - started
                beamed.method = "本文在线方法"
                return beamed
        # 保底：没有让窗口、电量都够的方案时，取最好的可行修复；原计划若其实可行也参与比较。
        options = [c for c in pool if c.result is not None and c.result.feasible]
        if base.feasible:
            options.append(Instruction("fallback", "本文在线方法", plan, base, 0.0, "原计划"))
        if options:
            best = min(options, key=lambda c: _rank(c.result, c.plan))
            same = best.plan is plan
            return Instruction(
                "fallback", "本文在线方法", best.plan, best.result, time.perf_counter() - started,
                "保底：" + ("原计划仍可行，但" if same else f"采用{best.note or best.kind}，但")
                + "没有找到让接机窗口和电量都够的方案（" + assess_safety(best.result, t_now).summary() + "）",
            )
        return Instruction("infeasible", "本文在线方法", plan, base, time.perf_counter() - started, "没有可行修复")
    except DeadlineExceeded:
        return Instruction("infeasible", "本文在线方法", plan, None, time.perf_counter() - started, "已到在线时限")


def layer_baseline(plan, world, events, t_now, deadline: float | None = None) -> SimResult:
    return simulate(plan, world, SpeedModel(world.params, events, t_now), deadline=deadline)


def drone_customer_count(plan: Plan) -> int:
    return sum(len(sortie.customers) for truck in plan.trucks for sortie in truck.sorties)


def _rank(result: SimResult, plan: Plan) -> tuple:
    """接受规则：先可行且窗口、电量都够；再费用优先；费用本质相同时优先更多合法空运客户。"""
    status = assess_safety(result)
    good = result.feasible and not status.window_insufficient and not status.energy_insufficient
    return (0 if good else 1, 0 if result.feasible else 1, round(result.cost, 6), -drone_customer_count(plan))


def layer1(plan: Plan, world: World, events: tuple[SpeedEvent, ...], t_now: float, budget_s: float, deadline: float | None = None) -> Instruction:
    """毫秒到约一两百毫秒的局部修复，不是完整重搜。

    用户选定规则：整班重算后仍可行，且尚未完成的接机窗口、电量都够，就保持原计划；
    只有接机窗口不够、电量不够或整班不可行时才修复。偏紧但余量为正不提前修。
    """
    started = time.perf_counter()
    layer_deadline = started + budget_s
    if deadline is not None:
        layer_deadline = min(layer_deadline, deadline)
    deadline = layer_deadline
    speed = SpeedModel(world.params, events, t_now)
    base = simulate(plan, world, speed, deadline=deadline)
    base_status = assess_safety(base, t_now)
    if not base_status.needs_repair:
        return Instruction("maintain", "本文在线方法-第一层", plan, base, time.perf_counter() - started, "重算后仍可行，接机窗口和电量都够")
    future_stops = {
        (tr.truck_id, tr.stop_index)
        for tr in base.traces
        if tr.kind == "customer" and tr.stop_index is not None and tr.departure_s + 1e-6 >= t_now
    }
    future_launches = {(item["truck_id"], tuple(item["customers"])) for item in base.launches if item["t_sep"] + 1e-6 >= t_now}
    base_launch = {
        (item["truck_id"], tuple(item["customers"])): (item["arc"], item["mileage"])
        for item in base.launches
    }
    candidates: list[Instruction] = []

    def consider(kind: str, trial: Plan, note: str) -> None:
        if time.perf_counter() > phase["end"]:
            return
        try:
            scored = simulate(trial, world, speed, deadline=phase["end"])
        except DeadlineExceeded:
            return
        if _rewrote_past_launch(scored, base_launch, t_now):
            return
        candidates.append(Instruction(kind, "本文在线方法-第一层", trial, scored, time.perf_counter() - started, note))

    # 每一类局部修复最多用掉第一层时间的一部分，避免前一类（如逐站等待）把时间用光，
    # 后面的重选放飞、换路、改接机点来不及试。最后一类可以用到第一层结束。
    phase = {"end": deadline}

    def set_phase(fraction: float | None) -> None:
        if fraction is None:
            phase["end"] = deadline
        else:
            phase["end"] = min(deadline, started + max(0.0, deadline - started) * fraction)

    def timed_out() -> bool:
        return time.perf_counter() > phase["end"]

    # 1. 本站等待：只作用于尚未离开的停靠。
    set_phase(0.3)
    trace_of = {
        (tr.truck_id, tr.stop_index): tr
        for tr in base.traces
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

    # 先试出问题的接机停靠，再按到达先后试其余尚未离开的停靠，不截断前几个。
    wait_stops = sorted(future_stops, key=_wait_priority)
    for truck_id, stop_index in wait_stops:
        for extra in (30.0, 60.0, min(120.0, world.params.extra_dwell_s)):
            if timed_out():
                break
            trial = deepcopy(plan)
            target = _truck(trial, truck_id)
            target.waits[stop_index] = target.waits.get(stop_index, 0.0) + extra
            consider("wait", trial, "本站等待")

    # 2. 未放飞航次：在尚未驶过的弧上重选连续放飞里程。
    set_phase(0.55)
    for truck in plan.trucks:
        for sortie in truck.sorties:
            if (truck.truck_id, tuple(sortie.customers)) not in future_launches and base.launches:
                continue
            for arc_id, mileage in _launch_options(world, truck, sortie, speed):
                if timed_out():
                    break
                trial = deepcopy(plan)
                edited = _sortie(trial, truck.truck_id, sortie)
                if edited is None:
                    continue
                edited.launch_arc = arc_id
                edited.launch_mileage = mileage
                consider("relaunch", trial, "重选连续放飞里程")

    # 3. 改尚未执行路段的路径：避开已可见事件所在的弧，下一客户不变；禁弧写进计划以便后续保留。
    set_phase(0.7)
    hot = _active_event_arcs(events, t_now)
    if hot:
        for truck in plan.trucks:
            started_legs = _legs_started(base, truck.truck_id, t_now)
            for leg in range(len(truck.stops) + 1):
                if leg in started_legs or timed_out():
                    continue
                trial = deepcopy(plan)
                target = _truck(trial, truck.truck_id)
                stored = dict(getattr(target, "leg_bans", None) or {})
                stored[leg] = tuple(sorted(set(stored.get(leg, ())) | set(hot)))
                target.leg_bans = stored
                consider("reroute", trial, "改尚未执行路段的路径")

    # 4. 改接机点：所属卡车尚未真正进库时，可改约到已访问或未访问的客户点，必要时插入折返停靠。
    set_phase(0.95)
    from .construct import _rebind_sorties

    for truck in plan.trucks:
        if truck_entered_depot(base, truck.truck_id, t_now):
            continue
        open_index = first_open_stop_index(truck, base, t_now)
        for sortie in list(truck.sorties):
            if recovery_already_done(base, truck, sortie, t_now):
                continue
            launched = not (
                (truck.truck_id, tuple(sortie.customers)) in future_launches or not base.launches
            )
            min_index = open_index if launched or open_index > sortie.launch_leg else sortie.launch_leg
            targets = iter_recovery_targets(truck, world, min_index=min_index, allow_insert=True)
            for target in targets:
                if timed_out():
                    break
                if target.kind == "existing" and target.index == sortie.recovery_index:
                    continue
                trial = apply_recovery(
                    plan,
                    truck.truck_id,
                    sortie,
                    target,
                    world,
                    _rebind_sorties,
                    speed,
                    deadline,
                    keep_launch=launched,
                )
                if trial is None:
                    continue
                consider("move_recovery", trial, "改约接机点")

    # 5. 调整同车两机的回收顺序。
    set_phase(None)
    for truck in plan.trucks:
        for index, stop in enumerate(truck.stops):
            slots = [s.drone_slot for s in truck.sorties if s.recovery_index == index]
            if len(slots) < 2 or timed_out():
                continue
            trial = deepcopy(plan)
            target_stop = _truck(trial, truck.truck_id).stops[index]
            target_stop._recovery_order = list(reversed(slots))  # type: ignore[attr-defined]
            consider("reorder", trial, "调整同车两机回收顺序")

    feasible = [c for c in candidates if c.result is not None and c.result.feasible]
    good = [c for c in feasible if not assess_safety(c.result, t_now).needs_repair]
    if good:
        best = min(good, key=lambda c: _rank(c.result, c.plan))
        best.elapsed_s = time.perf_counter() - started
        return best
    # 没有让窗口、电量都够的方案：把最好的可行修复交给上层，由上层决定是否进束搜索或保底。
    if feasible:
        best = min(feasible, key=lambda c: _rank(c.result, c.plan))
        return Instruction(
            "layer1_failed", "本文在线方法-第一层", best.plan, best.result, time.perf_counter() - started,
            "第一层只有仍不够的可行修复：" + best.note,
        )
    return Instruction("layer1_failed", "本文在线方法-第一层", plan, base, time.perf_counter() - started, "第一层没有找到可行修复")


def _legs_started(result: SimResult, truck_id: int, t_now: float) -> set[int]:
    started = set()
    for tv in result.traversals:
        if tv.truck_id == truck_id and tv.t_enter_s < t_now - 1e-6:
            started.add(tv.leg)
    return started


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
    """按层扩展，每层只保留最好的 K 个部分解。只改受影响车辆尚未执行的剩余任务。"""
    started = time.perf_counter()
    wall = started + budget_s if deadline is None else min(deadline, started + budget_s)
    speed = SpeedModel(world.params, events, t_now)
    try:
        base = simulate(plan, world, speed, deadline=wall)
    except DeadlineExceeded:
        return Instruction("infeasible", "本文在线方法-束搜索", plan, None, time.perf_counter() - started, "时限")
    base_launch = {
        (item["truck_id"], tuple(item["customers"])): (item["arc"], item["mileage"])
        for item in base.launches
    }
    ids = list(affected_ids) if affected_ids else infer_affected(base, world)[0]
    if not ids:
        return Instruction("infeasible", "本文在线方法-束搜索", plan, base, time.perf_counter() - started, "没有受影响车辆")
    current = plan
    current_result = base
    for truck_id in ids:
        check_deadline(wall)
        truck = _truck(current, truck_id)
        fixed, pending, kept_sorties = _split_remaining(truck, current_result, t_now)
        limit = min(4, len(pending))
        beam: list[tuple[float, list[tuple]]] = [(current_result.cost, [])]
        found = None
        for depth in range(limit):
            check_deadline(wall)
            cand: list[tuple[float, list[tuple]]] = []
            for cost, choices in beam:
                cid = pending[depth]
                options = [("ground", cid)] if depth == 0 and t_now > 0 else _choices(world, cid)
                for choice in options:
                    trial_choices = choices + [choice]
                    trial = _materialize(current, world, truck_id, fixed, pending, trial_choices, kept_sorties)
                    scored = simulate(trial, world, speed, deadline=wall)
                    if _rewrote_past_launch(scored, base_launch, t_now):
                        continue
                    if depth == limit - 1 and scored.feasible:
                        found = (trial, scored)
                        break
                    cand.append((scored.cost, trial_choices))
                if found:
                    break
            if found:
                break
            cand.sort(key=lambda item: item[0])
            beam = cand[:k]
        if found is None:
            for _, choices in beam:
                check_deadline(wall)
                trial = _materialize(current, world, truck_id, fixed, pending, choices, kept_sorties)
                scored = simulate(trial, world, speed, deadline=wall)
                if scored.feasible and not _rewrote_past_launch(scored, base_launch, t_now):
                    found = (trial, scored)
                    break
        if found is not None:
            current, current_result = found
    if current_result is not None and current_result.feasible and current is not plan:
        return Instruction("beam", "本文在线方法-束搜索", current, current_result, time.perf_counter() - started, f"K={k}")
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
