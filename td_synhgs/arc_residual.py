"""TD-ARF：分时弧段残差融合。已被会合契约融合取代，不再是本文方法。

别人搜的状态不一样。

- Vidal 等人的混合遗传（仓库里的 TD-SynHGS）搜的是巨路径种群。
  适应度是成本名次加多样性名次，子代用顺序交叉，再做教育。
  分时车速只出现在评价函数里。
- Prins 的进化算法搜的是排列，Split 负责把排列切成路线。
- Sacramento 等人的自适应大邻域在客户集合上破坏再修复。
  他们的模型是一车一机、一航次一客户，不是这里的场景。
- Fan 等人的 Q 学习（仓库里的 Fan-Q）把状态设成搜索进度、近期是否改进、
  接机裕度，动作是 12 个破坏/修复。学的是「下一步用哪个算子」。

本场景里卡车速度按钟点分段，无人机速度不变。慢时段里卡车多走的绕路又贵又慢，
同一时段的接机窗口却更宽；快时段里卡车便宜，接机窗口变紧。
遗传和 Q 表都不把「这个客户此刻在卡车上还是在航次里、卡车正处在哪个时段」
当作搜索状态。

TD-ARF 搜的就是这个残差。正残差：轻货还在慢时段的卡车上，绕路按
(1/时段系数 − 1) 放大。负残差：航次落在自由流时段，接机裕度低于告警。
抬升把客户插到时段系数较小的弧段旁边，再重做航次，让无人机去接这段慢弧。
折回把客户插到时段系数较大的弧段上，让便宜的卡车自己送。
两条都要经过航次重做和整班仿真，费用下降才提交。
客户记忆只记「动这个客户值不值」，不记 12 个算子的 Q 值。

切分、路网米、航次强化、联合重建、结构重启仍在共用层，对照臂照常调用。
航次强化上限用共用解码器的默认值。
"""
from __future__ import annotations

from math import inf
from random import Random
from time import perf_counter

from .aerial_insert import improve_air_insertions
from .construct import build_plan, intensify_sorties
from .deadline import DeadlineExceeded, check_deadline
from .hgs import (
    _deadline_stub,
    _empty_plan,
    _evaluate,
    _from_sequences,
    _rank_key,
    _sequences,
)
from .permutation import Decoder
from .search_budget import SearchRecord, Stage, spend_search_budget
from .shared_search import rebind_plan, road_meters, structural_restart
from .speeds import SpeedModel

COMMIT_EVALS = int(Decoder.decode.__defaults__[0])


def truck_congestion_residual(detour_m: float, factor: float) -> float:
    """慢时段把卡车绕路放大。自由流系数是 1，残差为 0。"""
    if factor <= 0.0:
        return 0.0
    return max(0.0, float(detour_m)) * (1.0 / factor - 1.0)


def sortie_sync_residual(span_m: float, slack_s: float, warning_s: float, factor: float, free_flow: float) -> float:
    """自由流里接机偏紧才是负残差。慢时段窗口更宽，不把航次判成负担。"""
    if warning_s <= 0.0 or factor + 1e-9 < free_flow or slack_s >= warning_s:
        return 0.0
    return -max(0.0, float(span_m)) * (warning_s - slack_s) / warning_s


def host_score(delta_m: float, factor: float, lift: bool) -> float:
    """抬升把绕路打折后放进慢时段；折回按真实卡车时间放进快时段。"""
    if factor <= 0.0:
        return inf
    return float(delta_m) * factor if lift else float(delta_m) / factor


def touch_memory(memory: dict, customer: int, improved: bool, gain: float) -> dict:
    current = float(memory.get(customer, 0.0))
    out = dict(memory)
    out[customer] = current + gain if improved else current * 0.9
    return out


def choose_customer(residual: dict, memory: dict):
    """取残差加记忆后绝对值最大的客户。正数抬升，负数折回。全零则不动。"""
    if not residual:
        return None

    def score(cid: int) -> float:
        return float(residual[cid]) + float(memory.get(cid, 0.0))

    chosen = max(residual, key=lambda cid: abs(score(cid)))
    if abs(score(chosen)) <= 1e-9:
        return None
    return chosen


def relocate_for_period(sequences, customer: int, depart: dict, meters, factor_of, lift: bool):
    """把客户从原路线拿掉，按分时宿主费用插回去。"""
    cleared = [[cid for cid in seq if cid != customer] for seq in sequences]
    best = None
    for route_index, seq in enumerate(cleared):
        for index, (left, right) in enumerate(zip([0, *seq], [*seq, 0])):
            delta = _meter(meters, left, customer) + _meter(meters, customer, right) - _meter(meters, left, right)
            if delta == inf:
                continue
            when = 0.0 if left == 0 else float(depart.get(left, 0.0))
            score = host_score(delta, factor_of(when), lift)
            item = (score, route_index, index)
            if best is None or item < best:
                best = item
    if best is None:
        if cleared:
            cleared[0].append(customer)
        return cleared
    _score, route_index, index = best
    cleared[route_index].insert(index, customer)
    return cleared


def _meter(table, left, right) -> float:
    return table.get(left, {}).get(right, inf)


def _free_flow_factor(params) -> float:
    return max(factor for _start, _end, factor in params.speed_factors)


def _departure_of(traces) -> dict:
    found = {}
    for trace in traces:
        if trace.kind == "customer" and trace.customer_id is not None:
            found[trace.customer_id] = trace.departure_s
    return found


def _flights(plan) -> dict:
    found = {}
    for route in plan.trucks:
        for sortie in route.sorties:
            for cid in sortie.customers:
                found[cid] = (route, sortie)
    return found


def _detour(meters, seq, customer: int) -> float:
    if customer not in seq:
        return 0.0
    index = seq.index(customer)
    left = 0 if index == 0 else seq[index - 1]
    right = 0 if index + 1 == len(seq) else seq[index + 1]
    delta = _meter(meters, left, customer) + _meter(meters, customer, right) - _meter(meters, left, right)
    if delta == inf:
        return 0.0
    return delta


def _recovery_slack(traces, truck_id: int, recovery_customer: int, slot: int, warning: float) -> float:
    for trace in traces:
        if trace.truck_id != truck_id or trace.customer_id != recovery_customer:
            continue
        slacks = [window["U"] - window["r"] for window in trace.window if window.get("drone_slot") == slot]
        if slacks:
            return min(slacks)
    return warning


def customer_residual(plan, result, world, meters) -> dict:
    """每个客户一个残差。正数要抬升给无人机，负数要把航次折回卡车。"""
    params = world.params
    free = _free_flow_factor(params)
    warning = params.slack_trigger_s
    depart = _departure_of(result.traces)
    flights = _flights(plan)
    residual = {}
    for route, seq in zip(plan.trucks, _sequences(plan)):
        for cid in seq:
            mass = world.mass(cid)
            if cid in flights:
                host, sortie = flights[cid]
                recovery = host.stops[sortie.recovery_index].customer_id if host.stops else None
                origin = 0 if sortie.launch_leg <= 0 else host.stops[sortie.launch_leg - 1].customer_id
                span = 0.0 if recovery is None else _meter(meters, origin, recovery)
                if span == inf:
                    span = 0.0
                when = depart.get(recovery, depart.get(cid, 0.0))
                slack = _recovery_slack(result.traces, host.truck_id, recovery, sortie.drone_slot, warning)
                residual[cid] = sortie_sync_residual(span, slack, warning, params.period_factor(when), free)
                continue
            if mass > params.drone_kg:
                residual[cid] = 0.0
                continue
            when = depart.get(cid, 0.0)
            residual[cid] = truck_congestion_residual(_detour(meters, seq, cid), params.period_factor(when))
    return residual


class ArcResidualSearch:
    def __init__(self, world, seed, start=None, method_name=None):
        self.world = world
        self.start = start
        self.method = method_name or "TD-ARF"
        self.rng = Random(seed)
        self.record = SearchRecord()
        self.memory: dict = {}
        self.moves = 0
        self.lifts = 0
        self.folds = 0
        self.shared_restarts = 0
        self.joint_calls = 0
        self.current = None
        self.keep_sorties = True
        self.distance = "road"
        self.use_joint = True
        self.use_restart = True
        self.refine_departures = True
        self.commit_evals = COMMIT_EVALS

    def shared_layer(self) -> dict:
        return dict(
            retain=bool(self.keep_sorties),
            road_insertion=self.distance == "road",
            joint_rebuild=bool(self.use_joint),
            structural_restart=bool(self.use_restart),
        )

    def advance(self, world, seconds):
        self.world = world
        return spend_search_budget(self, world, seconds)

    def _advance_stage(self, world, stop, main_only):
        seconds = max(0.0, stop - perf_counter())
        speed = SpeedModel(world.params)
        stage = Stage(
            self.record, world, speed, seconds, True, stop=stop, main_only=main_only,
            keep_sorties=False, refine=self.refine_departures is not None,
        )
        interrupted = False
        with stage.observing():
            try:
                self._ensure(world, speed, stage.main_end)
                while perf_counter() < stage.main_end:
                    check_deadline(stage.main_end)
                    stage.keep_sorties = False
                    stage.try_escape()
                    self._move(world, speed, stage.main_end)
            except DeadlineExceeded:
                interrupted = perf_counter() < stage.main_end
            if not main_only:
                stage.polish(
                    lambda plan, result, host, spd, until: improve_air_insertions(
                        plan, result, host, spd, until, keep=False,
                    ),
                    self.record.best,
                )
        if self.record.best is not None:
            self.record.best.plan.method = self.method
            return self.record.best, interrupted
        if self.current is not None:
            return self.current, interrupted
        return _deadline_stub(_empty_plan(world, self.method), self.method), interrupted

    def _ensure(self, world, speed, deadline):
        if self.current is not None:
            return
        if self.start is not None:
            prepared = rebind_plan(self.start, world, speed, deadline)
        else:
            prepared = build_plan(world, self.method, self.rng, peel=False, deadline=deadline)
        anchor = _evaluate(prepared, world, speed, self.method, deadline)
        self.current = anchor
        if anchor.result.feasible:
            return
        decoder = Decoder(world, anchor, speed, False, "road")
        ranked = []
        for order in decoder.seeds:
            check_deadline(deadline)
            order = tuple(order)
            ranked.append((decoder.split_cost(order, deadline), order))
        ranked.sort()
        for _proxy, order in ranked[: max(1, world.n_trucks)]:
            check_deadline(deadline)
            ind = decoder.decode(order, deadline, max_evals=self.commit_evals)
            if self.current is None or _rank_key(ind) < _rank_key(self.current):
                self.current = ind
            if ind.result.feasible:
                return

    def _move(self, world, speed, deadline):
        plan = self.record.best.plan if self.record.best is not None else self.current.plan
        result = self.record.best.result if self.record.best is not None else self.current.result
        meters = road_meters(world, deadline)
        residual = customer_residual(plan, result, world, meters)
        customer = choose_customer(residual, self.memory)
        before = result.raw_cost if result.feasible else None
        if customer is None:
            if not self.use_restart:
                return
            rebuilt, _scored, _meta = structural_restart(
                plan, world, speed, deadline, self.rng, keep_sorties=False,
            )
            self.shared_restarts += 1
            self.joint_calls += 1
            ind = _evaluate(rebuilt, world, speed, self.method, deadline)
        else:
            lift = residual.get(customer, 0.0) + float(self.memory.get(customer, 0.0)) > 0.0
            edited = self._edit(plan, world, result, meters, customer, lift, deadline)
            if lift:
                self.lifts += 1
            else:
                self.folds += 1
            self.joint_calls += 1
            ind = _evaluate(edited, world, speed, self.method, deadline)
        self.moves += 1
        improved = (
            ind is not None and ind.result.feasible and self.record.best is not None
            and (before is None or self.record.best.result.raw_cost < before - 1e-9)
        )
        gain = 0.0 if before is None or self.record.best is None else before - self.record.best.result.raw_cost
        if customer is not None:
            self.memory = touch_memory(self.memory, customer, improved, gain)
        if ind is not None and (self.current is None or _rank_key(ind) < _rank_key(self.current)):
            self.current = ind

    def _edit(self, plan, world, result, meters, customer: int, lift: bool, deadline):
        sequences = relocate_for_period(
            _sequences(plan), customer, _departure_of(result.traces), meters,
            world.params.period_factor, lift,
        )
        check_deadline(deadline)
        drafted = _from_sequences(plan, sequences)
        return intensify_sorties(
            drafted, world, self.rng, deadline=deadline,
            max_evals=self.commit_evals, keep_flights=(),
        )
