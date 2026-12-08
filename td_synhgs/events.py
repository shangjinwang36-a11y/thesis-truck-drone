"""按班前计划的路径与时刻，把走廊事件落到车队当天会碾压的路段上。"""

from __future__ import annotations

import random

from .plan import Plan, World
from .simulate import ArcTraversal, SimResult, simulate
from .speeds import SpeedEvent, SpeedModel
from .params import Params


def events_from_traversals(
    traversals: list[ArcTraversal],
    corridors: list[tuple[int, ...]],
    seed: int,
    p: Params,
    amplitude: float | None = None,
    sign: float | None = None,
    window: tuple[float, float] | None = None,
    arc_ids: tuple[int, ...] | None = None,
) -> tuple[SpeedEvent, ...]:
    """在实际碾压的走廊上放 20 分钟、幅度 ±amp 的事件。groups_per_seed 默认 1。

    若已给定 window 与 arc_ids，则只改幅度，便于同一班前计划的 5/15/25% 对照。
    """
    amp = p.event_amplitude if amplitude is None else amplitude
    if window is not None and arc_ids is not None:
        chosen_sign = 1.0 if sign is None else sign
        t0, t1 = window
        return (
            SpeedEvent(
                arc_ids=tuple(arc_ids),
                t_start_s=t0,
                t_end_s=t1,
                multiplier=1.0 + chosen_sign * amp,
            ),
        )
    base = choose_event_placement(traversals, corridors, seed, p)
    if base is None:
        return ()
    chosen_arcs, t0, t1, chosen_sign = base
    return (
        SpeedEvent(
            arc_ids=tuple(chosen_arcs),
            t_start_s=t0,
            t_end_s=t1,
            multiplier=1.0 + chosen_sign * amp,
        ),
    )


def _traversed_candidates(traversals: list[ArcTraversal], corridors, p: Params) -> list[tuple]:
    """候选：某辆车在一个 20 分钟窗口内实际驶过的弧。

    窗口从该车某次进弧时刻开始，长度固定为扰动时长。弧集合取窗口内该车驶过、且属于
    同一条走廊的弧；该车窗口内驶过的全部弧也作为一个候选。只收实际碾压的弧，不硬套 group_size。
    """
    duration = p.event_duration_s
    corr_of: dict[int, list[tuple[int, ...]]] = {}
    for group in corridors:
        if group:
            for arc in group:
                corr_of.setdefault(arc, []).append(tuple(group))
    by_truck: dict[int, list[ArcTraversal]] = {}
    for tv in traversals:
        by_truck.setdefault(tv.truck_id, []).append(tv)
    seen = set()
    out = []
    for truck_id in sorted(by_truck):
        tvs = sorted(by_truck[truck_id], key=lambda x: x.t_enter_s)
        for tv in tvs:
            t0 = max(0.0, tv.t_enter_s)
            if t0 > p.horizon_s - 1e-9:
                continue
            win = [x for x in tvs if x.t_leave_s > t0 + 1e-9 and x.t_enter_s < t0 + duration - 1e-9]
            if not win:
                continue
            groups = []
            for x in win:
                for g in corr_of.get(x.arc_id, []):
                    if g not in groups:
                        groups.append(g)
            arc_sets = []
            for g in groups:
                members = set(g)
                arc_sets.append(tuple(dict.fromkeys(x.arc_id for x in win if x.arc_id in members)))
            arc_sets.append(tuple(dict.fromkeys(x.arc_id for x in win)))
            for arcs in arc_sets:
                key = (truck_id, arcs, round(t0, 3))
                if arcs and key not in seen:
                    seen.add(key)
                    out.append((truck_id, arcs, t0))
    return out


def _placement_score(plan: Plan, world: World, arcs, t0: float, sign: float, base_status) -> tuple:
    """用锁定的最大幅度 25% 评估：优先让尚未完成的接机窗口或电量不够，其次整班不可行，再次压紧余量。"""
    from .margins import assess_safety

    p = world.params
    probe = max(p.event_sensitivity) if p.event_sensitivity else 0.25
    ev = (SpeedEvent(tuple(arcs), t0, t0 + p.event_duration_s, 1.0 + sign * probe),)
    result = simulate(plan, world, SpeedModel(p, ev, None))
    status = assess_safety(result)
    we = status.window_insufficient or status.energy_insufficient
    win_drop = _drop(base_status.min_window_margin_s, status.min_window_margin_s)
    en_drop = _drop(base_status.min_energy_margin_kwh, status.min_energy_margin_kwh)
    return (1 if we else 0, 1 if not result.feasible else 0, round(win_drop, 3), round(en_drop, 6))


def _drop(before: float, after: float) -> float:
    if before == float("inf") or after == float("inf"):
        return 0.0
    return before - after


def choose_event_placement(
    traversals: list[ArcTraversal],
    corridors: list[tuple[int, ...]],
    seed: int,
    p: Params,
    plan: Plan | None = None,
    world: World | None = None,
    base: SimResult | None = None,
) -> tuple[tuple[int, ...], float, float, float] | None:
    """选出一组车队在某 20 分钟窗口内实际会驶过的走廊弧，以及窗口起点和正负号。

    给定班前计划时，逐个评估候选：优先选择在锁定幅度下会让尚未完成的接机窗口或电量
    不够（或整班不可行）的走廊，其次选择把这些余量压得最紧的走廊。扰动时长和幅度不变。
    """
    if not traversals:
        return None
    rng = random.Random(seed)
    duration = p.event_duration_s
    candidates = _traversed_candidates(traversals, corridors, p)
    if not candidates:
        return None
    if plan is not None and world is not None:
        from .margins import assess_safety

        if base is None or not getattr(base, "traversals", None):
            base = simulate(plan, world, SpeedModel(p))
        base_status = assess_safety(base)
        scored = []
        for truck_id, arcs, t0 in candidates:
            for sign in (-1.0, 1.0):
                scored.append((_placement_score(plan, world, arcs, t0, sign, base_status), arcs, t0, sign))
        best = max(item[0] for item in scored)
        ties = [item for item in scored if item[0] == best]
        rng.shuffle(ties)
        _, arcs, t0, sign = ties[0]
        return tuple(arcs), t0, t0 + duration, sign

    # 没有班前计划可评估时，保留原来的随机选择。
    rng.shuffle(candidates)
    _, arcs, t0 = candidates[0]
    sign = rng.choice((-1.0, 1.0))
    return tuple(arcs), t0, t0 + duration, sign


def _fallback_from_path(
    traversals: list[ArcTraversal],
    duration: float,
    latest_start: float,
) -> tuple | None:
    if not traversals:
        return None
    t_first = min(item.t_enter_s for item in traversals)
    t_last = max(item.t_leave_s for item in traversals)
    earliest = max(0.0, min(t_first, latest_start))
    latest = min(latest_start, max(earliest, t_last))
    group = tuple(dict.fromkeys(item.arc_id for item in traversals))
    return (group, earliest, latest, list(traversals))


def placement_and_events(
    plan: Plan,
    world: World,
    seed: int,
    p: Params,
    amplitude: float | None = None,
    placement: tuple[tuple[int, ...], float, float, float] | None = None,
    result: SimResult | None = None,
) -> tuple[tuple[SpeedEvent, ...], tuple[tuple[int, ...], float, float, float] | None]:
    """对一个班前计划生成事件。placement 复用时只改幅度。"""
    if placement is None:
        scored = result if result is not None and getattr(result, "traversals", None) else None
        if scored is None or not scored.traversals:
            scored = simulate(plan, world, SpeedModel(p))
        placement = choose_event_placement(scored.traversals, world.network.corridors, seed, p, plan=plan, world=world, base=scored)
    if placement is None:
        return (), None
    arcs, t0, t1, sign = placement
    events = events_from_traversals(
        [],
        world.network.corridors,
        seed,
        p,
        amplitude=amplitude,
        sign=sign,
        window=(t0, t1),
        arc_ids=arcs,
    )
    return events, placement


def build_events_for_plan(
    plan: Plan,
    world: World,
    seed: int,
    p: Params,
    amplitude: float | None = None,
    placement: tuple[tuple[int, ...], float, float, float] | None = None,
    result: SimResult | None = None,
) -> tuple[SpeedEvent, ...]:
    events, _ = placement_and_events(plan, world, seed, p, amplitude, placement, result)
    return events
