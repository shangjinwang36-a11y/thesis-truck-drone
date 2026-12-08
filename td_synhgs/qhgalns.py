"""Q-HGALNS 对照基线。

用 Q 表选择破坏/修复算子。它不是本文方法，也不替代 TD-SynHGS。
解码器、时限和规划车速表与班前方法相同。
"""

from __future__ import annotations

import math
import random
from copy import deepcopy

from . import construct as sortie_search
from .aerial_insert import improve_air_insertions
from .construct import SearchStats, build_plan, intensify_sorties
from .deadline import DeadlineExceeded, check_deadline
from .hgs import Individual, _evaluate, _from_sequences, _rank_key, _sequences
from .search_budget import SearchRecord, Stage
from .plan import World
from .speeds import SpeedModel

OPERATORS = ("remove_random", "remove_route", "repair_random", "repair_nearest")


def q_hgalns(world: World, time_limit_s: float, seed: int) -> Individual:
    return QSearch(seed).advance(world, time_limit_s)


class QSearch:
    def __init__(self, seed, start=None):
        self.rng = random.Random(seed + 17)
        self.record = SearchRecord()
        self.stats = SearchStats()
        self.q = {op: 0.0 for op in OPERATORS}
        self.epsilon = .2
        self.step = 0
        self.start = start
        self.current = None

    def advance(self, world, seconds):
        name = "Q-HGALNS"
        speed = SpeedModel(world.params)
        stage = Stage(self.record, world, speed, seconds, True)
        sortie_search.LAST_SEARCH_STATS = self.stats
        with stage.observing():
            try:
                if self.current is None:
                    plan = self.start or build_plan(world, name, self.rng, peel=True,
                                                    deadline=stage.main_end, stats=self.stats)
                    self.current = _evaluate(plan, world, speed, name, stage.main_end)
                    self.record.consider(plan, self.current.result, stage.elapsed())
                    self.start = None
                while True:
                    check_deadline(stage.main_end)
                    escaped = stage.try_escape()
                    if escaped:
                        self.current = escaped
                    op = _choose(self.q, self.epsilon, self.rng)
                    plan = _apply(self.current.plan, world, op, self.rng, stage.main_end, self.stats)
                    trial = _evaluate(plan, world, speed, name, stage.main_end)
                    # 不可行解的罚分约 1e6。若直接写入 Q 表，一次失败就会永久废掉该算子。
                    reward = q_reward(self.current.result.cost, trial.result.cost, trial.result.feasible)
                    self.q[op] = .8*self.q[op] + .2*reward
                    delta = trial.result.cost - self.current.result.cost
                    t0 = max(1e-6, .02*max(self.current.result.cost, 1e-6)/math.log(2))
                    temp = t0 * (1e-3 ** min(1., self.step/500.))
                    if trial.result.feasible and (delta <= 0 or self.rng.random() < math.exp(-delta/max(temp, 1e-9))):
                        self.current = trial
                    self.record.consider(plan, trial.result, stage.elapsed())
                    self.step += 1
                    if self.step % 50 == 0:
                        self.epsilon = max(.05, self.epsilon*.95)
            except DeadlineExceeded:
                pass
            best = self.record.best
            if self.current and (best is None or _rank_key(self.current) <= _rank_key(best)):
                best = self.current
            stage.polish(improve_air_insertions, best)
        if self.record.best:
            return self.record.best
        from .hgs import _deadline_stub, _empty_plan
        return self.current or _deadline_stub(_empty_plan(world, name), name)


def _choose(q_table, epsilon, rng: random.Random) -> str:
    if rng.random() < epsilon:
        return rng.choice(OPERATORS)
    return max(OPERATORS, key=lambda op: q_table[op])


def q_reward(current_cost: float, trial_cost: float, feasible: bool) -> float:
    """相对改进，截断到 [-1, 1]。不可行解只记一次失败，不把罚分写进 Q 表。"""
    if not feasible:
        return -1.0
    scale = max(abs(current_cost) * 0.05, 1e-6)
    return max(-1.0, min(1.0, (current_cost - trial_cost) / scale))


def _point(world: World, ident: int) -> tuple[float, float]:
    if ident == 0:
        return world.depot_xy
    customer = world.customers[ident]
    return customer.x, customer.y


def _insertion_delta(world: World, seq: list[int], index: int, ident: int) -> float:
    left = 0 if index == 0 else seq[index - 1]
    right = 0 if index == len(seq) else seq[index]
    ax, ay = _point(world, left)
    bx, by = _point(world, right)
    cx, cy = _point(world, ident)
    return math.hypot(ax - cx, ay - cy) + math.hypot(cx - bx, cy - by) - math.hypot(ax - bx, ay - by)


def _edit_sequences(sequences: list[list[int]], op: str, rng: random.Random, world: World) -> list[list[int]]:
    """四个动作都是破坏后再修复。旧实现只搬一个客户，或只反转第一条路线。"""
    sequences = [list(seq) for seq in sequences]
    customers = [cid for seq in sequences for cid in seq]
    if len(customers) < 2:
        return sequences
    count = max(1, min(len(customers) - 1, len(customers) // 8))
    if op == "remove_route":
        donors = [seq for seq in sequences if seq]
        removed = list(rng.choice(donors))
        if len(removed) == len(customers):
            removed = rng.sample(customers, count)
        greedy = True
    elif op == "repair_nearest":
        anchor = rng.choice(customers)
        removed = sorted(customers, key=lambda cid: math.hypot(*[a - b for a, b in zip(_point(world, cid), _point(world, anchor))]))[:count]
        greedy = True
    elif op == "repair_random":
        removed = rng.sample(customers, count)
        greedy = False
    else:
        removed = rng.sample(customers, count)
        greedy = True
    pending = set(removed)
    sequences = [[cid for cid in seq if cid not in pending] for seq in sequences]
    order = list(dict.fromkeys(removed))
    rng.shuffle(order)
    for cid in order:
        if not greedy:
            dst = rng.randrange(len(sequences))
            sequences[dst].insert(rng.randrange(len(sequences[dst]) + 1), cid)
            continue
        best = None
        for route, seq in enumerate(sequences):
            for index in range(len(seq) + 1):
                delta = _insertion_delta(world, seq, index, cid)
                if best is None or delta < best[0]:
                    best = (delta, route, index)
        _, route, index = best
        sequences[route].insert(index, cid)
    return sequences


def _apply(plan, world: World, op: str, rng: random.Random, deadline: float | None = None, stats: SearchStats | None = None):
    sequences = _edit_sequences(_sequences(plan), op, rng, world)
    flat = [cid for seq in sequences for cid in seq]
    if set(flat) != set(world.customers) or len(flat) != len(set(flat)):
        return deepcopy(plan)
    rebuilt = _from_sequences(plan, sequences)
    rebuilt.method = "Q-HGALNS"
    # 序列改写后系统重做航次，而不是只随机剥两次。
    rebuilt = intensify_sorties(rebuilt, world, rng, deadline=deadline, max_evals=140, stats=stats)
    rebuilt.method = "Q-HGALNS"
    return rebuilt
