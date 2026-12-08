"""班前搜索的计时、主评价和同等的 8% 逃逸/抛光预算。各臂共用。"""
from __future__ import annotations

from contextlib import contextmanager
from copy import deepcopy
from time import perf_counter

from .construct import aerial_count
from .deadline import DeadlineExceeded
from .escape import compound_search
from .launch_positions import refine_launches
from .simulate import scored_plan


class SearchRecord:
    def __init__(self):
        self.best = None
        self.best_at = None
        self.improvements = []
        self.last_gain_call = 0
        self.elapsed = self.local_seconds = 0.
        self.main_calls = self.local_calls = 0
        self.points = []
        self.distinct = set()
        self.next_escape = 0
        self.escapes = []
        self.returned_seconds = 0.
        self.returned_main_calls = 0

    def consider(self, plan, result, elapsed):
        if not result.feasible:
            return
        cost = getattr(result, "raw_cost", result.cost)
        from .hgs import Individual
        if self.best is not None:
            previous = getattr(self.best.result, "raw_cost", self.best.result.cost)
            if cost > previous or (cost == previous and aerial_count(plan) <= aerial_count(self.best.plan)):
                return
            self.best_at = elapsed
            self.improvements.append((elapsed, cost, self.main_calls))
            self.last_gain_call = self.main_calls
        else:
            self.best_at = elapsed
            self.improvements.append((elapsed, cost, self.main_calls))
            self.last_gain_call = 0
        self.best = Individual(deepcopy(plan), result)

    def plateau(self):
        if len(self.points) < 6 or self.best is None:
            return False
        return (all(p["distinct"] >= 4 for p in self.points[-4:])
                and self.points[-5]["cost"] is not None
                and self.points[-5]["cost"] - self.best.result.raw_cost <= .01)


def spend_search_budget(solver, world, seconds):
    """没用完的抛光时间退回主搜索，总截止不放宽。"""
    stop = perf_counter() + seconds
    result, interrupted = solver._advance_stage(world, stop, main_only=False)
    before = perf_counter()
    calls = solver.record.main_calls
    while not interrupted and perf_counter() < stop:
        result, interrupted = solver._advance_stage(world, stop, main_only=True)
    solver.record.returned_seconds += max(0., min(stop, perf_counter()) - before)
    solver.record.returned_main_calls += solver.record.main_calls - calls
    return result


class Stage:
    def __init__(self, record, world, speed, seconds, escape, *, stop=None, main_only=False,
                 keep_sorties=True, refine=True):
        self.record, self.world, self.speed = record, world, speed
        self.start = perf_counter()
        self.finish = self.start + seconds if stop is None else stop
        self.reserve = 0. if main_only else .08 * seconds
        self.main_end = self.finish - self.reserve
        self.escape = escape and not main_only
        self.spent = 0.
        self.local = False
        self.keep_sorties = keep_sorties
        self.refine = refine

    def observe(self, plan, world, speed, result):
        if perf_counter() > self.finish:
            return
        record = self.record
        if world is not self.world or speed.freeflow_only != self.speed.freeflow_only:
            return
        if (len(plan.trucks) != world.n_trucks or
                len({t.truck_id for t in plan.trucks}) != world.n_trucks):
            return
        if not result.feasible:
            assigned = [c for truck in plan.trucks for c in truck.assigned_customers()]
            # 缺客户或重复客户的中间方案不计入整班主评价。
            if len(assigned) != len(world.customers) or set(assigned) != set(world.customers):
                return
        if self.local:
            record.local_calls += 1
        else:
            record.main_calls += 1
            if len(record.distinct) < 4:
                record.distinct.add(plan.signature())
        if result.feasible and (record.best is None or result.raw_cost <= record.best.result.raw_cost):
            record.consider(plan, result, self.elapsed())
        if not self.local and record.main_calls % 10000 == 0:
            record.points.append(dict(
                evaluations=record.main_calls, distinct=len(record.distinct),
                cost=record.best.result.raw_cost if record.best else None, seconds=self.elapsed(),
            ))
            record.distinct.clear()

    def elapsed(self):
        return self.record.elapsed + perf_counter() - self.start

    @contextmanager
    def observing(self):
        token = scored_plan.set(self.observe)
        try:
            yield
        finally:
            scored_plan.reset(token)
            self.record.elapsed = self.elapsed()
            self.record.local_seconds += self.spent

    def try_escape(self):
        record = self.record
        blocks = len(record.points)
        if (not self.escape or record.best is None or blocks < max(2, record.next_escape)
                or (blocks - 2) * 10000 < record.last_gain_call):
            return None
        now = perf_counter()
        allowance = min(self.reserve / 4, self.reserve / 2 - self.spent, self.finish - now)
        if allowance <= 0:
            return None
        record.next_escape = blocks + 2
        moves = []
        self.local = True
        try:
            compound_search(
                record.best.plan, record.best.result, self.world, self.speed, now + allowance,
                moves, len(record.escapes) % len(record.best.plan.trucks), self.keep_sorties,
            )
        finally:
            self.local = False
            self.spent += perf_counter() - now
            self.main_end = self.finish - max(0., self.reserve - self.spent)
            record.escapes.append(dict(evaluations=record.main_calls, moves=moves))
        return record.best

    def polish(self, improve, incumbent):
        if incumbent is None or not incumbent.result.feasible or not incumbent.plan.trucks:
            return
        now = perf_counter()
        until = min(self.finish, now + self.reserve - self.spent)
        if until <= now:
            return
        self.local = True
        launch_seconds = min(1., .1 * (until - now)) if self.refine else 0.
        insert_until = until - launch_seconds
        try:
            try:
                plan, result = improve(incumbent.plan, incumbent.result, self.world, self.speed, insert_until)
                if perf_counter() <= until:
                    self.record.consider(plan, result, self.elapsed())
            except DeadlineExceeded:
                pass
            launch_start = perf_counter()
            if self.refine and launch_start < until:
                best = self.record.best or incumbent
                launch_until = min(until, launch_start + launch_seconds)
                plan, result, trials = refine_launches(best.plan, best.result, self.world, self.speed, launch_until)
                self.record.shared_launch_trials = getattr(self.record, "shared_launch_trials", 0) + trials
                if perf_counter() <= until:
                    self.record.consider(plan, result, self.elapsed())
                gain = best.result.raw_cost - self.record.best.result.raw_cost if self.record.best else 0.
                self.record.shared_launch_gain = getattr(self.record, "shared_launch_gain", 0.) + gain
        finally:
            self.spent += perf_counter() - now
            self.local = False
