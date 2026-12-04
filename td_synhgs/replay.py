"""整班回放。观测间隔 10 秒，事件驱动，不使用滚动时域。

把“重新审视”和“改计划”分开：
- 重新审视：走廊车速事件对当前时刻变为可见（knowledge_time）时，按更新后的实现表
  重算后续到站、接机窗口余量 U−r 和电量余量；到站累计变化 ≥ 60 秒也会促使一次审视。
- 是否改计划由在线方法自己决定。本文方法只在接机窗口不够、电量不够或整班不可行时才改；
  仍可行且窗口、电量都够时保持原计划。
班前已经偏紧的停靠不再被永久静默，但 t=0 且没有任何已可见扰动时不会触发。
depot_out / depot_in 不参与窗口、电量判断（进库没有接机）。
"""

from __future__ import annotations

import inspect
from dataclasses import dataclass, field

from .margins import assess_safety
from .online import Instruction, infer_affected
from .plan import Plan, World
from .simulate import SimResult, simulate
from .speeds import SpeedEvent, SpeedModel


@dataclass
class ReplayLog:
    t_s: float
    reasons: list[str]
    instruction: str
    method: str
    feasible: bool
    elapsed_s: float = 0.0
    note: str = ""
    needs_repair: bool = False


@dataclass
class ReplayOutcome:
    final: SimResult
    plan: Plan
    log: list[ReplayLog] = field(default_factory=list)


def call_policy(policy, plan, world, events, t_now: float, budget_s: float, seed: int | None, affected, critical, reasons, previous):
    """把回放上下文传给在线方法。只有签名里有 seed 的方法（快速 ALNS）才收到实验种子。"""
    kwargs = {
        "affected_ids": affected,
        "critical_stops": critical,
        "reasons": reasons,
        "previous_etas": previous,
    }
    try:
        params = inspect.signature(policy).parameters
    except (TypeError, ValueError):
        params = None
    if params is not None:
        if "seed" in params:
            kwargs["seed"] = plan.seed if seed is None else seed
        if not any(item.kind is inspect.Parameter.VAR_KEYWORD for item in params.values()):
            kwargs = {key: value for key, value in kwargs.items() if key in params}
        return policy(plan, world, events, t_now, budget_s, **kwargs)
    try:
        return policy(
            plan, world, events, t_now, budget_s,
            seed=plan.seed if seed is None else seed,
            affected_ids=affected,
            critical_stops=critical,
            reasons=reasons,
            previous_etas=previous,
        )
    except TypeError:
        return policy(plan, world, events, t_now, budget_s)


def replay(
    plan: Plan,
    world: World,
    events: tuple[SpeedEvent, ...],
    policy,
    budget_s: float,
    seed: int | None = None,
) -> ReplayOutcome:
    params = world.params
    t = 0.0
    committed = plan
    pred: SimResult | None = None
    last_eta: dict | None = None
    cumulative = 0.0
    known_mark = -1.0
    hold_failed = False
    # 最近一次审视时的状态签名；状态没变就不重复审视，避免每 10 秒重复调用在线方法。
    log: list[ReplayLog] = []
    while t <= params.horizon_s + 1e-9:
        newly_visible = pred is None or _newly_known(events, known_mark, t)
        if newly_visible:
            pred = simulate(committed, world, SpeedModel(params, events, t))
            etas = _etas(pred)
            if last_eta is not None:
                cumulative += _shift(last_eta, etas)
            last_eta = etas
            known_mark = t
            hold_failed = False
        assert pred is not None
        reasons: list[str] = []
        if newly_visible and _any_visible(events, t):
            reasons.append("event")
        if cumulative + 1e-9 >= params.eta_trigger_s:
            reasons.append("eta")
        status = assess_safety(pred, t)
        # 没有任何已可见扰动时，不因班前规划表本来就偏紧或不可行而审视。
        if _any_visible(events, t):
            if status.window_insufficient:
                reasons.append("window")
            if status.energy_insufficient:
                reasons.append("energy")
            if not pred.feasible:
                reasons.append("hard")
        review = bool(reasons) and (newly_visible or cumulative + 1e-9 >= params.eta_trigger_s)
        if review and not (hold_failed and reasons == ["hard"]):
            affected, critical = infer_affected(pred, world, reasons, last_eta)
            instr: Instruction = call_policy(
                policy, committed, world, events, t, budget_s, seed,
                affected, critical, reasons, last_eta,
            )
            ok = bool(instr.result and instr.result.feasible and instr.kind not in {"infeasible", "layer1_failed"})
            log.append(
                ReplayLog(
                    t, reasons, instr.kind, instr.method, ok, instr.elapsed_s,
                    getattr(instr, "note", ""), status.needs_repair,
                )
            )
            if ok:
                committed = instr.plan
                pred = instr.result
                last_eta = _etas(pred)
                cumulative = 0.0
                hold_failed = False
            else:
                hold_failed = True
                last_eta = _etas(pred)
                cumulative = 0.0
        if pred.feasible and pred.returns_s and max(pred.returns_s) <= t + 1e-6:
            break
        t += params.obs_interval_s
    final = simulate(committed, world, SpeedModel(params, events, None))
    return ReplayOutcome(final, committed, log)


def _any_visible(events, now: float) -> bool:
    return any(event.t_start_s <= now + 1e-9 for event in events)


def _newly_known(events, previous: float, now: float) -> bool:
    for event in events:
        if previous < event.t_start_s <= now + 1e-9:
            return True
    return False


def _etas(result: SimResult) -> dict:
    return {
        (tr.truck_id, tr.customer_id, tr.kind, tr.stop_index): tr.arrival_s
        for tr in result.traces
        if tr.kind != "depot_out"
    }


def _shift(old: dict, new: dict) -> float:
    total = 0.0
    for key, arrival in new.items():
        if key in old:
            total += abs(arrival - old[key])
    return total


def prime_trigger_keys(plan: Plan, world: World) -> tuple[set[tuple], set[tuple]]:
    """保留接口以兼容旧测试。

    旧实现用它把班前已经偏紧的停靠永久标为已触发。现在不再静默这些停靠：
    是否审视由“事件是否可见”决定，是否改计划由窗口余量、电量余量和整班可行性决定。
    """
    del plan, world
    return set(), set()
