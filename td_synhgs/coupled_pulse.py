"""TD-CPS：分时耦合脉冲搜索。本文的离线方法。

框架不是种群遗传，也不是 Q 表。一个在位方案，外加最多四个档案。
每一拍只做三种脉冲之一：空中、地面、耦合。地面脉冲先用巨路径的路网代理
费用挡掉明显更差的动作，被接受之后下一拍强制做空中脉冲。耦合脉冲把
路网遗憾插入和航次重做收成同一步。三种脉冲谁更常被选，由脉冲记账决定，
不是 12 动作上的 Q 表。

共用层（切分、12 动作、保留、联合重建、结构重启）对对照臂同样开放。
TD-SynHGS、Fan-Q、Q-original 不读这个记账，也不走「地面接受后强制空中」。
"""
from __future__ import annotations

from random import Random
from time import perf_counter

from .aerial_insert import improve_air_insertions
from .construct import build_plan, intensify_sorties
from .deadline import DeadlineExceeded, check_deadline
from .hgs import (
    _deadline_stub,
    _empty_plan,
    _evaluate,
    _rank_key,
    _sequences,
)
from .permutation import SHARED_ACTIONS, Decoder
from .search_budget import SearchRecord, Stage, spend_search_budget
from .shared_search import joint_rebuild, rebind_plan, structural_restart
from .speeds import SpeedModel

AIR, GROUND, COUPLE = 0, 1, 2


def accept_proxy(proxy: float, limit, draw: float, slack: float = 1.25, explore: float = 0.12) -> bool:
    """代理费用没有明显差于当前上界，或者抽到探索，才进入仿真。"""
    if limit is None:
        return True
    try:
        if proxy <= limit * slack:
            return True
    except TypeError:
        return True
    return draw < explore


def sample_pulse(ledger, stagnant: int, unit: float, explore: float) -> int:
    """按记账抽样。四分之一的拍均匀探索。停滞久了提高耦合脉冲的权重。"""
    if explore < 0.25:
        return int(unit * 3) % 3
    weights = [max(0.2, float(item)) for item in ledger]
    if stagnant >= 12:
        weights[COUPLE] *= 3.0
    total = sum(weights)
    mark = unit * total
    acc = 0.0
    for index, weight in enumerate(weights):
        acc += weight
        if mark <= acc:
            return index
    return COUPLE


def touch_ledger(ledger, pulse: int, improved: bool) -> list[float]:
    out = [float(item) for item in ledger]
    if improved:
        out[pulse] = out[pulse] + 1.0
    else:
        out[pulse] = max(0.4, out[pulse] * 0.97)
    return out


def giant_order(plan) -> tuple:
    return tuple(cid for seq in _sequences(plan) for cid in seq)


class CoupledPulseSearch:
    def __init__(self, world, seed, start=None, method_name=None):
        self.world = world
        self.start = start
        self.method = method_name or "TD-CPS"
        self.rng = Random(seed)
        self.record = SearchRecord()
        self.ledger = [1.0, 3.0, 0.6]
        self._last_restart_pulse = -1000
        self.pulses = 0
        self.proxy_skips = 0
        self.forced_air = 0
        self.joint_calls = 0
        self.shared_restarts = 0
        self.archive: list = []
        self.order = None
        self.working = None
        self.working_proxy = None
        self.current = None
        self.decoder = None
        self.proxy_limit = None
        self.stagnant = 0
        self.force_air = False
        self.keep_sorties = True
        self.distance = "road"
        self.use_joint = True
        self.use_restart = True
        self.refine_departures = True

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
                    self._pulse(world, stage)
                    self._maybe_restart(world, stage)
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
        if self.current is not None and self.decoder is not None:
            self.decoder.world = world
            self.decoder.speed = speed
            return
        if self.start is not None:
            prepared = rebind_plan(self.start, world, speed, deadline)
        else:
            prepared = build_plan(world, self.method, self.rng, peel=False, deadline=deadline)
        anchor = _evaluate(prepared, world, speed, self.method, deadline)
        self.decoder = Decoder(world, anchor, speed, False, "road")
        self.current = anchor
        self.order = giant_order(anchor.plan)
        ranked = []
        for order in self.decoder.seeds:
            check_deadline(deadline)
            order = tuple(order)
            ranked.append((self.decoder.split_cost(order, deadline), order))
        ranked.sort()
        for _proxy, order in ranked[:4]:
            check_deadline(deadline)
            ind = self.decoder.decode(order, deadline, max_evals=80)
            self.pulses += 1
            self._accept(ind, order, deadline)
        self.working = self.order
        self.working_proxy = self.proxy_limit

    def _pulse(self, world, stage):
        if self.current is None or self.decoder is None:
            return
        deadline = stage.main_end
        speed = stage.speed
        self.decoder.world = world
        self.decoder.speed = speed
        self.decoder.keep_sorties = False
        if self.force_air:
            kind = AIR
            self.force_air = False
            self.forced_air += 1
        else:
            kind = sample_pulse(self.ledger, self.stagnant, self.rng.random(), self.rng.random())
        before = self.record.best.result.raw_cost if self.record.best is not None else None
        if kind == GROUND and self.use_joint:
            ind = self._ground(world, deadline)
            if ind is None:
                self.proxy_skips += 1
                if self.proxy_skips % 8 == 0 and self.use_joint:
                    ind = self._couple(world, speed, deadline)
                    kind = COUPLE
                else:
                    return
        elif kind == COUPLE and self.use_joint:
            ind = self._couple(world, speed, deadline)
        else:
            ind = self._air(world, deadline)
            kind = AIR
        self.pulses += 1
        improved = self._improved(before, ind)
        self.ledger = touch_ledger(self.ledger, kind, improved)
        if improved:
            self.stagnant = 0
            if kind == GROUND:
                self.force_air = True
        else:
            self.stagnant += 1
        if ind is not None:
            self._accept(ind, giant_order(ind.plan), deadline)

    def _ground(self, world, deadline):
        order = self.working or self.order or giant_order(self.current.plan)
        if len(order) != len(world.customers):
            order = giant_order(self.current.plan)
        action = SHARED_ACTIONS[self.pulses % len(SHARED_ACTIONS)]
        phase = 0 if self.stagnant < 20 else 1
        base = self.record.best or self.current
        self.decoder.refresh_urgency(base)
        moved = tuple(self.decoder.move(order, action, phase, self.rng, deadline))
        proxy = self.decoder.split_cost(moved, deadline)
        limit = self.working_proxy if self.working_proxy is not None else self.proxy_limit
        if not accept_proxy(proxy, limit, self.rng.random(), slack=1.35, explore=0.30):
            return None
        ind = self.decoder.decode(moved, deadline, max_evals=140)
        if ind is not None and ind.result.feasible:
            ceiling = None
            if self.record.best is not None and self.record.best.result.feasible:
                ceiling = self.record.best.result.raw_cost * 1.12
            if ceiling is None or ind.result.raw_cost <= ceiling:
                self.working = moved
                self.working_proxy = proxy
        return ind

    def _air(self, world, deadline):
        self._anchor_best(world)
        plan = intensify_sorties(
            self.current.plan, world, self.rng, deadline=deadline, max_evals=48, keep_flights=(),
        )
        return _evaluate(plan, world, SpeedModel(world.params), self.method, deadline)

    def _couple(self, world, speed, deadline):
        self._anchor_best(world)
        size = len(world.customers)
        remove = max(2, size // 10)
        rebuilt = joint_rebuild(
            self.current.plan, world, speed, self.rng, deadline,
            remove=remove, keep_sorties=bool(self.keep_sorties),
        )
        self.joint_calls += 1
        rebuilt = intensify_sorties(
            rebuilt, world, self.rng, deadline=deadline, max_evals=36, keep_flights=(),
        )
        return _evaluate(rebuilt, world, speed, self.method, deadline)

    def _improved(self, before, ind) -> bool:
        if self.record.best is None or ind is None or not ind.result.feasible:
            return False
        after = self.record.best.result.raw_cost
        if before is None:
            return True
        return after < before - 1e-9

    def _accept(self, ind, order, deadline):
        if ind is None:
            return
        self._remember(ind)
        if self.current is None or _rank_key(ind) < _rank_key(self.current):
            self.current = ind
            customers = self.decoder.world.customers if self.decoder is not None else None
            if customers is not None and order and set(order) == set(customers) and len(order) == len(customers):
                self.order = tuple(order)
                if self.decoder is not None:
                    try:
                        proxy = self.decoder.split_cost(self.order, deadline)
                    except DeadlineExceeded:
                        return
                    if self.proxy_limit is None or proxy < self.proxy_limit:
                        self.proxy_limit = proxy
                    self.working = tuple(order)
                    self.working_proxy = proxy

    def _remember(self, ind):
        if not ind.result.feasible:
            return
        if self.current is not None and ind.signature == self.current.signature:
            return
        for index, old in enumerate(self.archive):
            if old.signature == ind.signature:
                if _rank_key(ind) < _rank_key(old):
                    self.archive[index] = ind
                return
        self.archive.append(ind)
        if len(self.archive) > 4:
            self.archive.sort(key=_rank_key)
            del self.archive[-1]

    def _maybe_restart(self, world, stage):
        if not self.use_restart or self.record.best is None or self.current is None:
            return
        if self.stagnant < 48 or self.pulses - self._last_restart_pulse < 40:
            return
        self._last_restart_pulse = self.pulses
        before = self.record.best.result.raw_cost
        rebuilt, _scored, _meta = structural_restart(
            self.record.best.plan, world, stage.speed, stage.main_end, self.rng, keep_sorties=False,
        )
        self.shared_restarts += 1
        ind = _evaluate(rebuilt, world, stage.speed, self.method, stage.main_end)
        order = giant_order(rebuilt)
        adopted = False
        if set(order) == set(world.customers) and len(order) == len(world.customers):
            self._remember(ind)
            if _rank_key(ind) < _rank_key(self.current):
                self.current = ind
                self.order = order
                adopted = True
        if not adopted and self.archive:
            jump = min(self.archive, key=_rank_key)
            if jump.signature != self.current.signature and _rank_key(jump) <= _rank_key(self.current):
                self.current = jump
                self.order = giant_order(jump.plan)
        after = self.record.best.result.raw_cost if self.record.best is not None else before
        self.stagnant = 0 if after < before - 1e-9 else 16

    def _anchor_best(self, world):
        best = self.record.best
        if best is None:
            return
        if self.current is not None and _rank_key(self.current) <= _rank_key(best):
            return
        order = giant_order(best.plan)
        if set(order) != set(world.customers) or len(order) != len(world.customers):
            return
        self.current = best
        self.order = order
