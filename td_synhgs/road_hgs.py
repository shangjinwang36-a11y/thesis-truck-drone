"""TD-SynHGS 的种群核。

共用层是巨路径切分、12 个路网破坏修复、航次保留、联合重建和结构重启。
本文件只保留偏置适应度、OX 交叉、邻域日程，以及低于对照 160 次的强化预算。
种群规模读场景配置，比较协议里是 μ=6、λ=8。
"""
from __future__ import annotations

from random import Random
from time import perf_counter

from .aerial_insert import improve_air_insertions
from .construct import build_plan
from .deadline import DeadlineExceeded, check_deadline
from .hgs import (
    _deadline_stub,
    _empty_plan,
    _evaluate,
    _rank_key,
    _sequences,
)
from .permutation import Decoder, ox
from .search_budget import SearchRecord, Stage, spend_search_budget
from .shared_search import rebind_plan, structural_restart
from .speeds import SpeedModel


class RoadHGSSearch:
    def __init__(self, world, seed, mu=None, lam=None, variant="paired", start=None, method_name=None):
        self.world = world
        self.mu = world.params.mu if mu is None else mu
        self.lam = world.params.lam if lam is None else lam
        self.variant = variant
        self.start = start
        self.method = method_name or "TD-SynHGS"
        self.rng = Random(seed)
        self.record = SearchRecord()
        self.population: list = []
        self.stagnant = 0
        self.crossovers = 0
        self.joint_calls = 0
        self.shared_restarts = 0
        self.orders: list = []
        self.decoder = None
        # 共用层默认打开。对照臂用同一组开关；关掉任何一项都要写进协议。
        self.keep_sorties = True
        self.distance = "road"
        self.use_joint = True
        self.use_restart = True
        self.refine_departures = True
        self.use_rendezvous = True
        self.educate_incumbent = True
        self.refresh_population = True
        self.ground_education = True
        self._last_restart_cost = None

    def shared_layer(self) -> dict:
        return dict(
            retain=bool(self.keep_sorties),
            road_insertion=self.distance == "road",
            joint_rebuild=bool(self.use_joint) and self.educate_incumbent is not None and bool(self.ground_education),
            structural_restart=bool(self.use_restart) and self.refresh_population is not None,
            rendezvous=bool(self.use_rendezvous),
        )

    def advance(self, world, seconds):
        self.world = world
        return spend_search_budget(self, world, seconds)

    def _advance_stage(self, world, stop, main_only):
        seconds = max(0., stop - perf_counter())
        speed = SpeedModel(world.params)
        stage = Stage(
            self.record, world, speed, seconds, True, stop=stop, main_only=main_only,
            keep_sorties=self.keep_sorties, refine=self.refine_departures is not None,
        )
        interrupted = False
        with stage.observing():
            try:
                self._ensure_population(world, speed, stage.main_end)
                while perf_counter() < stage.main_end:
                    check_deadline(stage.main_end)
                    # 停滞够久时，8% 逃逸也不再锁航次。旗标本身仍开着。
                    stage.keep_sorties = bool(self.keep_sorties and self.stagnant < 8)
                    stage.try_escape()
                    self._generation(world, stage)
                    self._maybe_restart(world, stage)
            except DeadlineExceeded:
                interrupted = perf_counter() < stage.main_end
            if not main_only:
                stage.polish(
                    lambda plan, result, host, spd, until: improve_air_insertions(
                        plan, result, host, spd, until, keep=self.keep_sorties,
                    ),
                    self.record.best,
                )
        if self.record.best is not None:
            self.record.best.plan.method = self.method
            return self.record.best, interrupted
        if self.population:
            return min(self.population, key=_rank_key), interrupted
        return _deadline_stub(_empty_plan(world, self.method), self.method), interrupted

    def _lns_enabled(self) -> bool:
        return bool(self.use_joint) and self.educate_incumbent is not None and bool(self.ground_education)

    def _ensure_population(self, world, speed, deadline):
        if self.population and self.decoder is not None and len(self.orders) == len(self.population):
            self.decoder.world = world
            self.decoder.speed = speed
            return
        if self.start is not None:
            prepared = rebind_plan(self.start, world, speed, deadline)
        else:
            prepared = build_plan(world, self.method, self.rng, peel=False, deadline=deadline)
        anchor = _evaluate(prepared, world, speed, self.method, deadline)
        # 巨路径切分和 12 个破坏修复是共用解码器。保留开关先关掉，由代数日程再打开。
        self.decoder = Decoder(world, anchor, speed, False, self.distance if self.distance in ("road", "euclidean") else "road")
        self.population = []
        self.orders = []
        _, evals = education_budget(0, False)
        for order in self.decoder.seeds:
            if len(self.population) >= self.mu:
                break
            check_deadline(deadline)
            ind = self.decoder.decode(order, deadline, max_evals=evals)
            self.population.append(ind)
            self.orders.append(tuple(order))
        if len(self.population) < 2:
            self.population.append(anchor)
            self.orders.append(tuple(self.decoder.initial))

    def _with_rendezvous(self, ind, world, speed, deadline):
        """共用会合开约。更好才替换这个子代。对照臂和本文方法都走这里。"""
        if not self.use_rendezvous or ind is None or not ind.result.feasible:
            return ind
        from .rendezvous import apply_rendezvous
        found = apply_rendezvous(ind.plan, ind.result, world, speed, deadline, self.rng)
        if found is None:
            return ind
        trial, _key = found
        repaired = _evaluate(trial, world, speed, self.method, deadline)
        if repaired.result.feasible and _rank_key(repaired) < _rank_key(ind):
            return repaired
        return ind

    def _pick_index(self, fitness):
        group = [self.rng.randrange(len(self.population)) for _ in range(min(3, len(self.population)))]
        return min(group, key=lambda index: fitness[id(self.population[index])])

    def _generation(self, world, stage):
        if len(self.population) < 2 or self.decoder is None:
            return
        self.decoder.world = world
        self.decoder.speed = stage.speed
        _focus, phase, repeats = neighborhood_policy(self.stagnant)
        catalog = shared_action_catalog()
        _remove, evals = education_budget(self.stagnant, False)
        weight = 0.15 if self.stagnant < 3 else 0.45
        ox_rate = 0.35 if self.stagnant < 3 else 0.60
        fitness = population_fitness(self.population, weight)
        deadline = stage.main_end
        before = self.record.best.result.raw_cost if self.record.best is not None else None
        children = []
        child_orders = []
        elite = min(range(len(self.population)), key=lambda index: _rank_key(self.population[index]))
        for child_index in range(self.lam):
            check_deadline(deadline)
            first = self._pick_index(fitness)
            second = self._pick_index(fitness)
            better = first if _rank_key(self.population[first]) <= _rank_key(self.population[second]) else second
            # 前半个子代只在当前精英上换共用邻域，后半子代才做 OX。选择压力在这里，不在算子本身。
            if child_index < self.lam // 2:
                order = self.orders[elite]
                better = elite
            elif self.rng.random() < ox_rate:
                order = ox(self.orders[first], self.orders[second], self.rng)
            else:
                order = self.orders[better]
            action = catalog[child_index % len(catalog)]
            elite_child = child_index < self.lam // 2
            use_retain = retain_for_child(self.keep_sorties, self.stagnant, elite_child)
            self.decoder.keep_sorties = use_retain
            if self._lns_enabled():
                self.decoder.refresh_urgency(self.population[better])
                if use_retain:
                    self.decoder.use_flights(self.population[better].plan)
                for _move in range(repeats):
                    order = self.decoder.move(order, action, phase, self.rng, deadline)
                self.joint_calls += 1
            order = tuple(order)
            child_evals = elite_evaluations() if elite_child else evals
            ind = self.decoder.decode(order, deadline, max_evals=child_evals)
            ind = self._with_rendezvous(ind, world, stage.speed, deadline)
            if _rank_key(ind) < _rank_key(self.population[first]) and _rank_key(ind) < _rank_key(self.population[second]):
                _extra, longer = education_budget(self.stagnant, True)
                if longer > child_evals:
                    ind = self._with_rendezvous(
                        self.decoder.decode(order, deadline, max_evals=longer),
                        world, stage.speed, deadline,
                    )
            children.append(ind)
            child_orders.append(order)
            self.crossovers += 1
        paired = list(zip(self.orders, self.population)) + list(zip(child_orders, children))
        self.orders, self.population = self._survive(paired)
        after = self.record.best.result.raw_cost if self.record.best is not None else None
        if before is not None and after is not None and after < before - 1e-9:
            self.stagnant = 0
        elif before is None and after is not None:
            self.stagnant = 0
        else:
            self.stagnant += 1

    def _survive(self, paired):
        pool = [ind for _order, ind in paired]
        fitness = population_fitness(pool, 0.15 if self.stagnant < 3 else 0.45)
        elite = min(range(len(paired)), key=lambda index: _rank_key(paired[index][1]))
        ordered = sorted(range(len(paired)), key=lambda index: (fitness[id(paired[index][1])], _rank_key(paired[index][1])))
        kept = [paired[elite]]
        seen = {paired[elite][1].signature}
        for index in ordered:
            signature = paired[index][1].signature
            if signature in seen:
                continue
            seen.add(signature)
            kept.append(paired[index])
            if len(kept) == self.mu:
                break
        return [order for order, _ind in kept], [ind for _order, ind in kept]

    def _maybe_restart(self, world, stage):
        if not self.use_restart or self.refresh_population is None or self.record.best is None:
            return
        # 正式 plateau 字段仍按万次评价窗口计算。这里按代数停滞做结构重启，避免解码缓存把种群转空。
        if self.stagnant < 12 or self.stagnant % 12 != 0:
            return
        cost = self.record.best.result.raw_cost
        if self._last_restart_cost is not None and abs(self._last_restart_cost - cost) <= 1e-9 and self.stagnant % 24 != 0:
            return
        self._last_restart_cost = cost
        rebuilt, _scored, _meta = structural_restart(
            self.record.best.plan, world, stage.speed, stage.main_end, self.rng,
            keep_sorties=False,
        )
        self.shared_restarts += 1
        order = tuple(cid for seq in _sequences(rebuilt) for cid in seq)
        if set(order) != set(world.customers) or len(order) != len(world.customers):
            return
        ind = _evaluate(rebuilt, world, stage.speed, self.method, stage.main_end)
        if any(existing.signature == ind.signature for existing in self.population):
            return
        worst = max(range(len(self.population)), key=lambda index: _rank_key(self.population[index]))
        if _rank_key(ind) < _rank_key(self.population[worst]):
            self.population[worst] = ind
            self.orders[worst] = order


def education_budget(stagnant_generations: int, child_beats_parents: bool) -> tuple[int, int]:
    """专属调度：返回（抽出客户数，航次强化评价上限）。

    对照臂解码仍是 160 次强化。这里只决定种群子代花多少仿真，上限低于 160。
    """
    if child_beats_parents:
        return 2, 150
    if stagnant_generations >= 8:
        return 6, 128
    if stagnant_generations >= 3:
        return 3, 112
    return 1, 96


def shared_action_catalog() -> tuple[int, ...]:
    """共用解码器的 12 邻域动作号。定义在 permutation，对照臂和脉冲核读同一份。"""
    from .permutation import SHARED_ACTIONS
    return SHARED_ACTIONS


def elite_evaluations() -> int:
    """精英子代的强化上限。仍低于对照解码的 160 次。"""
    return 150


def retain_for_child(keep_sorties: bool, stagnant_generations: int, elite_child: bool) -> bool:
    """精英子代不锁航次。OX 子代只在停滞 3 到 7 代时保留，第 8 代起放开，便于结构扰动。"""
    if not keep_sorties or elite_child:
        return False
    return 3 <= stagnant_generations < 8


def neighborhood_policy(stagnant_generations: int) -> tuple[int, int, int]:
    """返回（共用 12 邻域中的动作号、破坏规模阶段、连续动作次数）。

    动作号与 Fan-Q / ALNS 的解码器相同。4 是最差绕路加遗憾插入，7 是时窗裕度加遗憾插入，
    10 是相关客户加遗憾插入。停滞 8 代之后用小段、连做三次。子代实际动作还按目录轮转。
    """
    if stagnant_generations >= 8:
        return 10, 2, 3
    if stagnant_generations >= 3:
        return 7, 1, 2
    return 4, 0, 1


def population_fitness(population, diversity_weight: float = 0.2) -> dict[int, tuple]:
    """可行优先，其次是成本名次与路线边多样性名次之和。数值越小越好。"""
    def edges(ind):
        found = set()
        for seq in _sequences(ind.plan):
            previous = 0
            for cid in seq:
                found.add((previous, cid))
                previous = cid
            found.add((previous, 0))
        return found

    def cost(ind):
        raw = ind.result.raw_cost if ind.result.feasible else ind.result.cost
        return (not ind.result.feasible, raw)

    order = sorted(population, key=cost)
    cost_rank = {id(ind): index for index, ind in enumerate(order)}
    edge_sets = {id(ind): edges(ind) for ind in population}
    diversity = {}
    for ind in population:
        mine = edge_sets[id(ind)]
        others = [edge_sets[id(other)] for other in population if other is not ind]
        if not others:
            diversity[id(ind)] = 0.0
            continue
        scores = []
        for other in others:
            union = mine | other
            scores.append(0.0 if not union else 1.0 - len(mine & other) / len(union))
        diversity[id(ind)] = sum(scores) / len(scores)
    div_order = sorted(population, key=lambda ind: -diversity[id(ind)])
    div_rank = {id(ind): index for index, ind in enumerate(div_order)}
    return {
        id(ind): (cost_rank[id(ind)] + diversity_weight * div_rank[id(ind)], cost(ind))
        for ind in population
    }


def intensify_sorties_bound(plan, world, rng, deadline, evals, kept):
    from .construct import intensify_sorties
    return intensify_sorties(
        plan, world, rng, deadline=deadline, max_evals=evals, keep_flights=kept,
    )
