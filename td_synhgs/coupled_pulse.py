"""TD-CPS：分时耦合脉冲搜索。本文的离线方法。

框架不是种群遗传，也不是 Q 表。一条在位巨路径（已提交的整班方案），一条影子巨路径
（未提交的探索）。每一拍只做三种脉冲之一：

- 空中：顺序不动，把当前最优的航次重做到共用解码器的强化上限。
- 地面：只改影子顺序。共用动作按耦合代理排序，然后用航次重做给这条顺序定价。
- 耦合：在位顺序与影子顺序做一次顺序交叉，交叉子代和在位子代都做航次重做，仿真更好的一条才提交。

地面或耦合改过的顺序，只有整班费用下降才写入在位方案。日程不看墙钟比例：
破坏规模、耦合加权和结构重启都按客户数伸缩。航次强化上限等于共用解码器的默认上限。
切分、12 动作、OX、保留、联合重建、结构重启都在共用模块里，对照臂可以调用。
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
    _rank_key,
    _sequences,
)
from .permutation import SHARED_ACTIONS, Decoder, ox
from .search_budget import SearchRecord, Stage, spend_search_budget
from .shared_search import rebind_plan, structural_restart
from .speeds import SpeedModel

AIR, GROUND, COUPLE = 0, 1, 2
# 与共用 Decoder.decode 的默认上限相同。强化自己会在邻域不再改进时停下。
COMMIT_EVALS = int(Decoder.decode.__defaults__[0])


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


def couple_boost_after(customers: int) -> int:
    """连续这么多拍没有改进，就把抽样重量拨给耦合脉冲。按客户数，不按墙钟。"""
    return max(1, int(customers) // 5)


def ruin_phase(stagnant: int, customers: int) -> int:
    """停滞越久，破坏段越小：先改结构，再在已经不错的顺序上收束。"""
    if stagnant < couple_boost_after(customers):
        return 0
    if stagnant < max(1, int(customers) // 2):
        return 1
    return 2


def sample_pulse(ledger, stagnant: int, unit: float, explore: float, couple_after: int = 10**9) -> int:
    """按记账抽样。四分之一的拍均匀探索。停滞超过 couple_after 时提高耦合脉冲的权重。"""
    if explore < 0.25:
        return int(unit * 3) % 3
    weights = [max(0.2, float(item)) for item in ledger]
    if stagnant >= couple_after:
        weights[COUPLE] *= 3.0
    total = sum(weights)
    mark = unit * total
    acc = 0.0
    for index, weight in enumerate(weights):
        acc += weight
        if mark <= acc:
            return index
    return COUPLE


def pick_screened_move(scored, draw: float):
    """四条共用动作里按耦合代理费用取最好的一条。四分之一的抽查改取次好。"""
    ranked = sorted(scored, key=lambda item: item[0])
    if len(ranked) > 1 and draw < 0.25:
        return ranked[1]
    return ranked[0]


def touch_ledger(ledger, pulse: int, improved: bool) -> list[float]:
    out = [float(item) for item in ledger]
    if improved:
        out[pulse] = out[pulse] + 1.0
    else:
        out[pulse] = max(0.4, out[pulse] * 0.97)
    return out


def giant_order(plan) -> tuple:
    return tuple(cid for seq in _sequences(plan) for cid in seq)


def covers(order, world) -> bool:
    return bool(order) and len(order) == len(world.customers) and set(order) == set(world.customers)


def couple_proxy(decoder, order, deadline) -> float:
    """路网切分费用减去轻货可飞绕路。只用于脉冲核挑动作，不代替仿真。

    绕路能被无人机拿走时，纯卡车最短会偏爱把这些客户留在卡车上。
    这里按航程把这类绕路从代理里减掉一截，再交给解码器做真正的航次。
    """
    road = decoder.split_cost(order, deadline)
    if road == inf:
        return road
    params = decoder.world.params
    bonus = 0.0
    seq = (0,) + tuple(order) + (0,)
    for index in range(1, len(seq) - 1):
        customer = seq[index]
        mass = decoder.mass[customer]
        if mass > params.drone_kg:
            continue
        reach = params.range_intercept_m - params.range_slope * mass
        if reach <= 0.0:
            continue
        left, right = seq[index - 1], seq[index + 1]
        if decoder.d[left][customer] > reach or decoder.d[customer][right] > reach or decoder.d[left][right] > reach:
            continue
        detour = decoder.d[left][customer] + decoder.d[customer][right] - decoder.d[left][right]
        if detour > 0.0:
            bonus += detour
    # 绕路米数就是卡车可能省下的米数。仿真会丢掉飞不了的部分，这里不另乘折扣。
    return road - bonus


class CoupledPulseSearch:
    def __init__(self, world, seed, start=None, method_name=None):
        self.world = world
        self.start = start
        self.method = method_name or "TD-CPS"
        self.rng = Random(seed)
        self.record = SearchRecord()
        self.ledger = [1.0, 1.0, 1.0]
        self.commit_evals = COMMIT_EVALS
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
        self.shadow = None
        self.shadow_proxy = None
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
            if not covers(order, world):
                continue
            ranked.append((couple_proxy(self.decoder, order, deadline), order))
        ranked.sort()
        # 每个卡车位一条种子就够双轨起步。航次强化用共用解码器的默认上限。
        seed_cap = max(2, world.n_trucks)
        feasible_orders = []
        for _proxy, order in ranked[:seed_cap]:
            check_deadline(deadline)
            ind = self.decoder.decode(order, deadline, max_evals=self.commit_evals)
            self.pulses += 1
            self._accept(ind, order, deadline)
            if ind is not None and ind.result.feasible:
                feasible_orders.append(order)
        if len(feasible_orders) > 1:
            self.shadow = feasible_orders[1]
        elif len(ranked) > 1:
            self.shadow = ranked[1][1]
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
            kind = sample_pulse(
                self.ledger, self.stagnant, self.rng.random(), self.rng.random(),
                couple_after=couple_boost_after(len(world.customers)),
            )
        before = self.record.best.result.raw_cost if self.record.best is not None else None
        if kind == GROUND and self.use_joint:
            ind = self._shadow_step(world, deadline)
            if ind is None:
                self.proxy_skips += 1
                return
        elif kind == COUPLE and self.use_joint:
            ind = self._fuse(world, deadline)
            if ind is None:
                self.proxy_skips += 1
                return
        else:
            ind = self._air(world, deadline)
            kind = AIR
        self.pulses += 1
        improved = self._improved(before, ind)
        self.ledger = touch_ledger(self.ledger, kind, improved)
        if improved:
            self.stagnant = 0
            if kind != AIR:
                self.force_air = True
        else:
            self.stagnant += 1
        if ind is not None:
            self._accept(ind, giant_order(ind.plan), deadline)

    def _phase(self, world) -> int:
        return ruin_phase(self.stagnant, len(world.customers))

    def _best_order(self, world):
        best = self.record.best
        if best is not None:
            order = giant_order(best.plan)
            if covers(order, world):
                return order
        if covers(self.order, world):
            return tuple(self.order)
        return giant_order(self.current.plan)

    def _screen(self, order, phase: int, deadline):
        base = self.record.best or self.current
        if base is not None:
            self.decoder.refresh_urgency(base)
        scored = []
        for offset in range(4):
            check_deadline(deadline)
            action = SHARED_ACTIONS[(self.pulses + offset) % len(SHARED_ACTIONS)]
            moved = tuple(self.decoder.move(order, action, phase, self.rng, deadline))
            scored.append((couple_proxy(self.decoder, moved, deadline), action, moved))
        return pick_screened_move(scored, 1.0), scored

    def _price(self, order, deadline):
        """航次重做之后才有资格提交。上限与共用解码器相同。"""
        self.joint_calls += 1
        return self.decoder.decode(order, deadline, max_evals=self.commit_evals)

    def _shadow_step(self, world, deadline):
        parent = self.shadow if covers(self.shadow, world) else self._best_order(world)
        chosen, scored = self._screen(parent, self._phase(world), deadline)
        _proxy, _action, moved = chosen
        self.shadow = moved
        self.shadow_proxy = _proxy
        ranked = sorted(scored, key=lambda item: item[0])
        if len(ranked) > 1 and ranked[0][2] == moved:
            self.shadow = ranked[1][2]
            self.shadow_proxy = ranked[1][0]
        return self._price(moved, deadline)

    def _fuse(self, world, deadline):
        """在位编辑和影子交叉各出一条顺序，两条都做航次重做，仿真更好的才返回。"""
        best = self._best_order(world)
        shadow = self.shadow if covers(self.shadow, world) else None
        phase = self._phase(world)
        chosen, scored = self._screen(best, phase, deadline)
        proposals = [chosen]
        parent = None
        if shadow is not None and shadow != best:
            parent = ox(best, shadow, self.rng)
        elif self.archive:
            donor = giant_order(min(self.archive, key=_rank_key).plan)
            if covers(donor, world) and donor != best:
                parent = ox(best, donor, self.rng)
        if parent is not None:
            crossed, _crossed_scored = self._screen(parent, phase, deadline)
            if crossed[2] != chosen[2]:
                proposals.append(crossed)
        ind = None
        kept = None
        for _proxy, _action, moved in proposals:
            trial = self._price(moved, deadline)
            if ind is None or _rank_key(trial) < _rank_key(ind):
                if kept is not None:
                    self.shadow = kept
                ind = trial
                kept = moved
            else:
                self.shadow = moved
        if self.shadow is None:
            ranked = sorted(scored, key=lambda item: item[0])
            alternate = ranked[1] if len(ranked) > 1 and ranked[0][2] == chosen[2] else ranked[0]
            self.shadow = alternate[2]
            self.shadow_proxy = alternate[0]
        return ind

    def _air(self, world, deadline):
        self._anchor_best(world)
        plan = intensify_sorties(
            self.current.plan, world, self.rng, deadline=deadline,
            max_evals=self.commit_evals, keep_flights=(),
        )
        return _evaluate(plan, world, SpeedModel(world.params), self.method, deadline)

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
            if self.decoder is not None and covers(order, self.decoder.world):
                self.order = tuple(order)
                try:
                    proxy = couple_proxy(self.decoder, self.order, deadline)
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
        if len(self.archive) > max(2, self.world.n_trucks):
            self.archive.sort(key=_rank_key)
            del self.archive[-1]

    def _maybe_restart(self, world, stage):
        if not self.use_restart or self.record.best is None or self.current is None:
            return
        customers = len(world.customers)
        if self.stagnant < customers or self.pulses - self._last_restart_pulse < customers:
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
        if covers(order, world):
            self._remember(ind)
            if _rank_key(ind) < _rank_key(self.current):
                self.current = ind
                self.order = order
                adopted = True
            else:
                self.shadow = order
        after = self.record.best.result.raw_cost if self.record.best is not None else before
        self.stagnant = 0 if after < before - 1e-9 else couple_boost_after(customers)

    def _anchor_best(self, world):
        best = self.record.best
        if best is None:
            return
        if self.current is not None and _rank_key(self.current) <= _rank_key(best):
            return
        order = giant_order(best.plan)
        if not covers(order, world):
            return
        self.current = best
        self.order = order
