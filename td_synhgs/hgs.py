"""TD-SynHGS：班前种群搜索。

种群 μ=25，每代子代 λ=40。初始化与解码都计入时限。
适应度只使用规划车速表。快速 ALNS 与 Q-HGALNS 不在本文件里。
"""

from __future__ import annotations

import random
import time
from copy import deepcopy
from dataclasses import dataclass

from . import construct as sortie_search
from .construct import SearchStats, aerial_count, build_plan, intensify_sorties
from .deadline import DeadlineExceeded, check_deadline
from .plan import Plan, Sortie, Stop, TruckRoute, World
from .simulate import SimResult, simulate
from .speeds import SpeedModel


@dataclass
class Individual:
    plan: Plan
    result: SimResult

    @property
    def signature(self) -> tuple:
        return tuple(tuple(truck.assigned_customers()) for truck in self.plan.trucks)


def td_synhgs(
    world: World,
    time_limit_s: float,
    seed: int,
    mu: int | None = None,
    lam: int | None = None,
    method_name: str | None = None,
    freeflow: bool = False,
) -> Individual:
    params = world.params
    mu = params.mu if mu is None else mu
    lam = params.lam if lam is None else lam
    rng = random.Random(seed)
    deadline = time.perf_counter() + time_limit_s
    speed = SpeedModel(params, freeflow_only=freeflow)
    name = method_name or params.offline_name
    stats = SearchStats()
    sortie_search.LAST_SEARCH_STATS = stats
    population: list[Individual] = []
    try:
        while len(population) < mu:
            check_deadline(deadline)
            plan = build_plan(world, name, rng, peel=True, deadline=deadline, stats=stats)
            population.append(_evaluate(plan, world, speed, name, deadline))
        while True:
            check_deadline(deadline)
            children: list[Individual] = []
            for _ in range(lam):
                check_deadline(deadline)
                first, second = _tournament(population, rng), _tournament(population, rng)
                child = _crossover(first.plan, second.plan, rng)
                child = _mutate(child, world, rng, deadline)
                # 交叉会清掉航次。子代在同一时限里重新做剥航次、并入、合并和改接机。
                child = intensify_sorties(child, world, rng, deadline=deadline, max_evals=160, stats=stats)
                children.append(_evaluate(child, world, speed, name, deadline))
            if not children:
                break
            population = _select(population + children, mu)
    except DeadlineExceeded:
        pass
    if not population:
        # 时限内一个个体都没有评完，返回不可行占位，不再做不计时解码。
        population.append(_deadline_stub(_empty_plan(world, name), name))
    best = min(population, key=_rank_key)
    best.plan.method = name
    return best


def _evaluate(plan: Plan, world: World, speed: SpeedModel, name: str, deadline: float | None = None) -> Individual:
    plan.method = name
    return Individual(plan, simulate(plan, world, speed, deadline=deadline))


def _empty_plan(world: World, name: str) -> Plan:
    trucks = [TruckRoute(i, [], []) for i in range(world.n_trucks)]
    return Plan(name, world.instance_name, world.seed, trucks)


def _deadline_stub(plan: Plan, name: str) -> Individual:
    """时限内没有完整评完任何个体时的不可行占位解。"""
    plan.method = name
    return Individual(
        plan,
        SimResult(
            False,
            ["deadline"],
            1.0e9,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            [],
            [],
        ),
    )




def _rank_key(ind: Individual) -> tuple:
    """可行且成本更低优先；成本实质相同时，保留空运客户更多的方案。"""
    cost = ind.result.cost if ind.result.cost == ind.result.cost else 1e18
    return (not ind.result.feasible, round(cost, 4), -aerial_count(ind.plan), cost)


def _tournament(pop: list[Individual], rng: random.Random) -> Individual:
    group = [rng.choice(pop) for _ in range(3)]
    return min(group, key=_rank_key)


def _select(pool: list[Individual], mu: int) -> list[Individual]:
    pool.sort(key=_rank_key)
    kept: list[Individual] = []
    seen = set()
    for ind in pool:
        if ind.signature in seen:
            continue
        seen.add(ind.signature)
        kept.append(ind)
        if len(kept) == mu:
            return kept
    for ind in pool:
        if len(kept) == mu:
            break
        kept.append(ind)
    return kept


def _sequences(plan: Plan) -> list[list[int]]:
    routes = []
    for truck in plan.trucks:
        seq = [stop.customer_id for stop in truck.stops if stop.ground]
        for sortie in truck.sorties:
            for cid in sortie.customers:
                if cid not in seq:
                    seq.insert(min(sortie.recovery_index, len(seq)), cid)
        routes.append(seq)
    return routes


def _from_sequences(template: Plan, sequences: list[list[int]]) -> Plan:
    trucks = []
    for truck, seq in zip(template.trucks, sequences):
        trucks.append(TruckRoute(truck.truck_id, [Stop(cid, True) for cid in seq], []))
    return Plan(template.method, template.instance, template.seed, trucks)


def _crossover(p1: Plan, p2: Plan, rng: random.Random) -> Plan:
    a = [cid for seq in _sequences(p1) for cid in seq]
    b = [cid for seq in _sequences(p2) for cid in seq]
    if len(a) != len(set(a)) or len(a) != len(b):
        return deepcopy(p1)
    left, right = sorted(rng.sample(range(len(a)), 2))
    child = [None] * len(a)
    child[left:right] = a[left:right]
    used = {cid for cid in child if cid is not None}
    fill = [cid for cid in b if cid not in used]
    pointer = 0
    for index in range(len(child)):
        if child[index] is None:
            child[index] = fill[pointer]
            pointer += 1
    counts = [max(1, len(seq)) for seq in _sequences(p1)]
    while sum(counts) > len(child) and max(counts) > 1:
        counts[counts.index(max(counts))] -= 1
    while sum(counts) < len(child):
        counts[counts.index(max(counts))] += 1
    sequences = []
    cursor = 0
    for count in counts:
        sequences.append([cid for cid in child[cursor:cursor + count]])
        cursor += count
    return _from_sequences(p1, sequences)


def _mutate(plan: Plan, world: World, rng: random.Random, deadline: float | None = None) -> Plan:
    sequences = _sequences(plan)
    kind = rng.randrange(3)
    if kind == 0 and sum(len(s) for s in sequences) >= 2:
        donors = [i for i, seq in enumerate(sequences) if seq]
        src = rng.choice(donors)
        cid = sequences[src].pop(rng.randrange(len(sequences[src])))
        dst = rng.randrange(len(sequences))
        sequences[dst].insert(rng.randrange(len(sequences[dst]) + 1), cid)
    elif kind == 1:
        route = rng.choice(sequences)
        if len(route) >= 2:
            i, j = rng.sample(range(len(route)), 2)
            route[i], route[j] = route[j], route[i]
    else:
        route = rng.choice(sequences)
        if len(route) >= 3:
            i, j = sorted(rng.sample(range(len(route)), 2))
            route[i:j] = reversed(route[i:j])
    rebuilt = _from_sequences(plan, sequences)
    # 空车没有客户时保持车辆数，分工仍然覆盖原客户集合。
    flat = [cid for seq in sequences for cid in seq]
    if set(flat) != set(world.customers) or len(flat) != len(world.customers):
        return deepcopy(plan)
    # 交叉和变异会清掉航次，随后由 intensify_sorties 重新构造。
    return rebuilt
