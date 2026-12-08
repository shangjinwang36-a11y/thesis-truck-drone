"""IGP-SALNS：分时同步自适应大邻域搜索。本文的离线方法。

主体是自适应大邻域搜索，不是另起一套框架。

Ropke 与 Pisinger 的 ALNS 用一组破坏/修复动作，按权重抽样，再用模拟退火决定收不收。
Sacramento、Pisinger、Røpke 把这套搜索用在卡车–无人机路径上。仓库里的 ALNS-AW 就是这条主线：
12 个共用动作、权重更新、模拟退火、同一套解码。Fan-Q 把权重换成了 Q 表，那是另一篇文献的做法，不是这里的主体。

本场景多出来的、主流 ALNS 状态里没有的东西，是分时会合。卡车速度按钟点分段，行程时间用 IGP，满足 FIFO。
无人机直线巡航，不随路面变慢。一份航次只有在「无人机飞到客户再飞到本车后续停靠点的时间」
不超过「卡车按出发时段开过这段路网的时间加站内等待」时才成立。慢时段把这段卡车时间拉长，
同一几何在 8 点能开约，在 10 点以后的自由流里可以不成立。

所以每次 ALNS 解码出候选之后，加一步同步修复：在已经通过上述时间检查、价值为正的契约里，
只打开价值最高的一份。价值是省下的卡车里程费和工时费减去电费。修复后的方案更优才替换候选，
然后再交给原来的模拟退火。破坏、权重、退火、解码都不改。对照臂 ALNS-AW 的 synchronize 是空的，
不会做这一步。
"""
from __future__ import annotations

from .construct import _peel_at
from .fan_search import ComparisonSearch
from .hgs import _evaluate, _rank_key, _sequences
from .rendezvous import _departures, _road, _straight, open_contract_value
from .shared_search import road_meters


def best_synchronized(plan, result, world, speed, deadline, rng):
    """价值最高、并且分时会合时间够用的一份开约。没有则不动。"""
    meters = road_meters(world, deadline)
    depart = _departures(result)
    chosen = None
    for truck in plan.trucks:
        stops = truck.stops
        for index, stop in enumerate(stops):
            if not stop.ground:
                continue
            mass = world.mass(stop.customer_id)
            if mass > world.params.drone_kg + 1e-9:
                continue
            prev = 0 if index == 0 else stops[index - 1].customer_id
            nxt = 0 if index + 1 == len(stops) else stops[index + 1].customer_id
            detour = (
                _road(meters, prev, stop.customer_id)
                + _road(meters, stop.customer_id, nxt)
                - _road(meters, prev, nxt)
            )
            when = 0.0 if index == 0 else depart.get((truck.truck_id, prev), 0.0)
            rec = index + 1
            if rec >= len(stops) or not stops[rec].ground:
                continue
            recovery = stops[rec].customer_id
            gap = _road(meters, prev, recovery)
            drone = _straight(world, prev, stop.customer_id) + _straight(world, stop.customer_id, recovery)
            value = open_contract_value(detour, gap, drone, when, speed, world.params, mass)
            if value is None or value <= 0.0:
                continue
            if chosen is None or value > chosen[0]:
                chosen = (value, truck, index, rec)
    if chosen is None:
        return None
    _value, truck, index, rec = chosen
    return _peel_at(plan, truck, index, world, speed, deadline, recovery_index=rec, rng=rng)


class IgpSalns(ComparisonSearch):
    """ALNS-AW 全套控制，解码之后多一次分时会合修复。"""

    def __init__(self, world, seed, start=None, method_name=None):
        super().__init__("ALNS-AW", seed, start)
        self.method = method_name or "IGP-SALNS"
        self.world = world
        self.sync_trials = 0
        self.sync_kept = 0

    def synchronize(self, candidate, order, world, speed, deadline):
        if candidate is None or not getattr(candidate.result, "feasible", False):
            return candidate, order
        trial = best_synchronized(candidate.plan, candidate.result, world, speed, deadline, self.rng)
        if trial is None:
            return candidate, order
        repaired = _evaluate(trial, world, speed, self.method, deadline)
        self.sync_trials += 1
        if not repaired.result.feasible or not _rank_key(repaired) < _rank_key(candidate):
            return candidate, order
        new_order = tuple(cid for seq in _sequences(repaired.plan) for cid in seq)
        if len(new_order) != len(set(new_order)) or len(new_order) != len(order):
            return candidate, order
        self.sync_kept += 1
        return repaired, new_order
