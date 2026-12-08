"""收尾时在保留已有航次的前提下做短程航次强化。各臂共用。"""
from __future__ import annotations

from random import Random

from .construct import intensify_sorties
from .deadline import DeadlineExceeded
from .shared_search import flight_keys
from .simulate import simulate


def improve_air_insertions(plan, result, world, speed, deadline, keep=True):
    kept = flight_keys(plan) if keep else ()
    try:
        improved = intensify_sorties(
            plan, world, Random(0), deadline=deadline, max_evals=12, keep_flights=kept,
        )
        scored = simulate(improved, world, speed, deadline=deadline)
    except DeadlineExceeded:
        return plan, result
    if scored.feasible and (not result.feasible or scored.raw_cost <= result.raw_cost + 1e-9):
        return improved, scored
    return plan, result
