"""Q-HGALNS 对照基线。

用 Q 表选择破坏/修复算子。它不是本文方法，也不替代 TD-SynHGS。
解码器、时限和规划车速表与班前方法相同。
"""

from __future__ import annotations

import random
import time
from copy import deepcopy

from . import construct as sortie_search
from .construct import SearchStats, build_plan, intensify_sorties
from .deadline import DeadlineExceeded, check_deadline
from .hgs import Individual, _evaluate, _from_sequences, _rank_key, _sequences
from .plan import World
from .speeds import SpeedModel

OPERATORS = ("remove_random", "remove_route", "repair_random", "repair_nearest")


def q_hgalns(world: World, time_limit_s: float, seed: int) -> Individual:
    rng = random.Random(seed + 17)
    deadline = time.perf_counter() + time_limit_s
    speed = SpeedModel(world.params)
    stats = SearchStats()
    sortie_search.LAST_SEARCH_STATS = stats
    try:
        current = _evaluate(build_plan(world, "Q-HGALNS", rng, peel=True, deadline=deadline, stats=stats), world, speed, "Q-HGALNS", deadline)
        current.plan.method = "Q-HGALNS"
        best = current
        q_table = {op: 0.0 for op in OPERATORS}
        epsilon = 0.2
        step = 0
        while True:
            check_deadline(deadline)
            op = _choose(q_table, epsilon, rng)
            trial_plan = _apply(current.plan, world, op, rng, deadline, stats)
            trial = _evaluate(trial_plan, world, speed, "Q-HGALNS", deadline)
            trial.plan.method = "Q-HGALNS"
            reward = current.result.cost - trial.result.cost
            q_table[op] = 0.7 * q_table[op] + 0.3 * reward
            # 可行且成本不更差才更新当前解；成本实质相同时，空运更多的方案排名更靠前。
            if trial.result.feasible and _rank_key(trial) < _rank_key(current):
                current = trial
            elif trial.result.feasible and rng.random() < 0.05:
                current = trial
            if trial.result.feasible and _rank_key(trial) < _rank_key(best):
                best = trial
            step += 1
            if step % 40 == 0:
                epsilon = max(0.02, epsilon * 0.9)
    except DeadlineExceeded:
        if "best" not in locals():
            from .hgs import _deadline_stub, _empty_plan
            best = _deadline_stub(_empty_plan(world, "Q-HGALNS"), "Q-HGALNS")
    best.plan.method = "Q-HGALNS"
    return best


def _choose(q_table, epsilon, rng: random.Random) -> str:
    if rng.random() < epsilon:
        return rng.choice(OPERATORS)
    return max(OPERATORS, key=lambda op: q_table[op])


def _apply(plan, world: World, op: str, rng: random.Random, deadline: float | None = None, stats: SearchStats | None = None):
    sequences = _sequences(plan)
    if op in {"remove_random", "remove_route"}:
        donors = [i for i, seq in enumerate(sequences) if seq]
        if donors:
            src = rng.choice(donors)
            index = rng.randrange(len(sequences[src])) if op == "remove_random" else len(sequences[src]) - 1
            cid = sequences[src].pop(index)
            dst = rng.randrange(len(sequences))
            at = rng.randrange(len(sequences[dst]) + 1)
            sequences[dst].insert(at, cid)
    elif op == "repair_nearest":
        for seq in sequences:
            if len(seq) >= 3:
                i, j = sorted(rng.sample(range(len(seq)), 2))
                seq[i:j] = list(reversed(seq[i:j]))
                break
    else:
        donors = [seq for seq in sequences if len(seq) >= 2]
        if donors:
            rng.shuffle(rng.choice(donors))
    flat = [cid for seq in sequences for cid in seq]
    if set(flat) != set(world.customers) or len(flat) != len(set(flat)):
        return deepcopy(plan)
    rebuilt = _from_sequences(plan, sequences)
    rebuilt.method = "Q-HGALNS"
    # 序列改写后系统重做航次，而不是只随机剥两次。
    rebuilt = intensify_sorties(rebuilt, world, rng, deadline=deadline, max_evals=140, stats=stats)
    rebuilt.method = "Q-HGALNS"
    return rebuilt
