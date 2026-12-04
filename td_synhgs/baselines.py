"""离线对照。都不是本文方法，也不进入整班回放的四组配对。

普通 HGS：同一套种群搜索，解码只用各路等级自由流，不乘分时系数。
通用 ALNS：随机选择破坏/修复，不用 Q 表。
PRS-VNS：在两条初始路线之间做路径重连，再做变邻域抖动。
"""

from __future__ import annotations

import random
import time

from .construct import build_plan
from .deadline import DeadlineExceeded, check_deadline
from .hgs import Individual, _crossover, _evaluate, _mutate, td_synhgs
from .plan import World
from .speeds import SpeedModel


def plain_hgs(world: World, time_limit_s: float, seed: int) -> Individual:
    return td_synhgs(world, time_limit_s, seed, method_name="HGS", freeflow=True)


def generic_alns(world: World, time_limit_s: float, seed: int) -> Individual:
    from .qhgalns import _apply

    rng = random.Random(seed + 101)
    deadline = time.perf_counter() + time_limit_s
    speed = SpeedModel(world.params)
    try:
        current = _evaluate(build_plan(world, "ALNS", rng, peel=False, deadline=deadline), world, speed, "ALNS", deadline)
        best = current
        while True:
            check_deadline(deadline)
            trial = _evaluate(_apply(current.plan, world, rng.choice(("remove_random", "remove_route", "repair_random", "repair_nearest")), rng, deadline), world, speed, "ALNS", deadline)
            if trial.result.feasible and trial.result.cost < best.result.cost:
                best = trial
            if trial.result.feasible and (not current.result.feasible or trial.result.cost <= current.result.cost or rng.random() < 0.1):
                current = trial
    except DeadlineExceeded:
        if "best" not in locals():
            from .hgs import _deadline_stub, _empty_plan
            best = _deadline_stub(_empty_plan(world, "ALNS"), "ALNS")
    best.plan.method = "ALNS"
    return best


def prs_vns(world: World, time_limit_s: float, seed: int) -> Individual:
    rng = random.Random(seed + 203)
    deadline = time.perf_counter() + time_limit_s
    speed = SpeedModel(world.params)
    try:
        left = _evaluate(build_plan(world, "PRS-VNS", rng, peel=False, deadline=deadline), world, speed, "PRS-VNS", deadline)
        right = _evaluate(build_plan(world, "PRS-VNS", rng, peel=True, deadline=deadline), world, speed, "PRS-VNS", deadline)
        best = left if left.result.cost <= right.result.cost else right
        while True:
            check_deadline(deadline)
            linked = _crossover(best.plan, right.plan if best is left else left.plan, rng)
            shaken = _mutate(linked, world, rng)
            trial = _evaluate(shaken, world, speed, "PRS-VNS", deadline)
            if trial.result.feasible and trial.result.cost < best.result.cost:
                best = trial
    except DeadlineExceeded:
        if "best" not in locals():
            from .hgs import _deadline_stub, _empty_plan
            best = _deadline_stub(_empty_plan(world, "PRS-VNS"), "PRS-VNS")
    best.plan.method = "PRS-VNS"
    return best
