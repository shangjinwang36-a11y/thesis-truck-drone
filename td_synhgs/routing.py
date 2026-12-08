"""在当前车速表上计算分时最短路。状态含进入弧，以便执行禁掉头和禁左。"""

from __future__ import annotations

import heapq
from dataclasses import dataclass

from .deadline import _wall, check_deadline, pop_cap, push_cap
from .network import Network
from .physics import igp_travel_time
from .speeds import SpeedModel


@dataclass(frozen=True)
class PathResult:
    nodes: tuple[int, ...]
    arcs: tuple[int, ...]
    travel_s: float
    distance_m: float

    @property
    def ok(self) -> bool:
        return self.travel_s < float("inf")


_CACHE: dict[tuple, PathResult] = {}
_CACHE_LIMIT = 20000


def _events_signature(events) -> tuple:
    """按事件内容而不是对象 id 区分缓存：对象释放后 id 会被复用，曾导致不同事件共用同一条缓存路径。"""
    return tuple((tuple(e.arc_ids), e.t_start_s, e.t_end_s, e.multiplier) for e in events)


_NET_TOKENS: dict[int, tuple[object, int]] = {}
_NET_COUNTER = [0]


def _network_token(net) -> int:
    """给每个 Network 对象一个不复用的编号，并保留引用防止对象释放后 id 被别的网络复用。"""
    entry = _NET_TOKENS.get(id(net))
    if entry is not None and entry[0] is net:
        return entry[1]
    _NET_COUNTER[0] += 1
    _NET_TOKENS[id(net)] = (net, _NET_COUNTER[0])
    return _NET_COUNTER[0]


def clear_route_cache() -> None:
    _CACHE.clear()


def _store(key, found: PathResult) -> None:
    if len(_CACHE) >= _CACHE_LIMIT:
        _CACHE.clear()
    _CACHE[key] = found


def shortest_path(
    net: Network,
    start: int,
    goal: int,
    depart_s: float,
    speed: SpeedModel,
    banned: frozenset[int] | None = None,
    deadline: float | None = None,
) -> PathResult:
    """FIFO 分时最短路。同一秒、同一已知事件、同一禁弧集合复用弧序列，行驶时间按查询时刻重算。"""
    check_deadline(deadline)
    if start == goal:
        return PathResult((start,), (), 0.0, 0.0)
    banned = banned or frozenset()
    knowledge = None if speed.knowledge_time is None else round(speed.knowledge_time, 3)
    key = (id(net), start, goal, int(math_floor(depart_s)), knowledge, banned, _events_signature(speed.events), _network_token(net))
    # 本文方法武装墙钟时，把本次查询的阶段上限压进去，缓存重算和最短路内部的 IGP 都会停。
    # 未武装时不压，快速 ALNS 和仅原站等待仍只走原来的显式时限。
    pushed = _wall is not None
    previous = push_cap(deadline if deadline is not None else _wall) if pushed else None
    try:
        cached = _CACHE.get(key)
        if cached is not None:
            travel = _time_along(net, cached.arcs, depart_s, speed)
            return PathResult(cached.nodes, cached.arcs, travel, cached.distance_m)
        found = _dijkstra(net, start, goal, depart_s, speed, banned, deadline)
        if found.ok:
            _store(key, found)
        return found
    finally:
        if pushed:
            pop_cap(previous)


def math_floor(value: float) -> int:
    return int(value // 1)


def _time_along(net: Network, arcs: tuple[int, ...], depart_s: float, speed: SpeedModel) -> float:
    t = depart_s
    for arc_id in arcs:
        arc = net.arcs[arc_id]
        dt = igp_travel_time(t, arc.length_m, lambda tt, a=arc: speed.change_at(a.road_class, tt, a.ident))
        if dt == float("inf"):
            return dt
        t += dt
    return t - depart_s


def _dijkstra(net, start, goal, depart_s, speed, banned, deadline: float | None = None) -> PathResult:
    heap: list[tuple[float, int, int, int]] = []
    counter = 0
    best: dict[tuple[int, int], float] = {(start, -1): depart_s}
    parent: dict[tuple[int, int], tuple[int, int, int]] = {}
    heapq.heappush(heap, (depart_s, counter, start, -1))
    goal_state = None
    while heap:
        # 墙钟未武装时仍每 32 次成功松弛查一次，与原来相同。武装后每次出堆都查，避免阶段时限被一整段松弛拖过。
        if _wall is not None or counter & 31 == 0:
            check_deadline(deadline)
        t, _, node, prev = heapq.heappop(heap)
        if t > best.get((node, prev), float("inf")) + 1e-9:
            continue
        if node == goal:
            goal_state = (node, prev)
            break
        for arc_id in net.outgoing.get(node, []):
            if arc_id in banned:
                continue
            if prev != -1 and not net.turn_allowed.get((prev, arc_id), False):
                continue
            arc = net.arcs[arc_id]
            dt = igp_travel_time(t, arc.length_m, lambda tt, a=arc: speed.change_at(a.road_class, tt, a.ident))
            if dt == float("inf"):
                continue
            arrive = t + dt
            state = (arc.head, arc_id)
            if arrive + 1e-9 < best.get(state, float("inf")):
                best[state] = arrive
                parent[state] = (node, prev, arc_id)
                counter += 1
                heapq.heappush(heap, (arrive, counter, arc.head, arc_id))
    if goal_state is None:
        return PathResult((start,), (), float("inf"), float("inf"))
    arcs_rev = []
    nodes_rev = [goal]
    state = goal_state
    # 父指针若成环，按状态数封顶，避免重建路径时停不下来。正常最短路的父链短于状态数，不受影响。
    guard = len(parent) + 1
    while state in parent and guard:
        guard -= 1
        node, prev, arc_id = parent[state]
        arcs_rev.append(arc_id)
        nodes_rev.append(node)
        state = (node, prev)
    if state in parent:
        return PathResult((start,), (), float("inf"), float("inf"))
    arcs = tuple(reversed(arcs_rev))
    nodes = tuple(reversed(nodes_rev))
    distance = sum(net.arcs[a].length_m for a in arcs)
    return PathResult(nodes, arcs, best[goal_state] - depart_s, distance)


def legal_outlets(net: Network, node: int, incoming_arc: int | None) -> list[int]:
    """从 node 出发、转向表允许的出路。incoming_arc 为 None 时计全部出弧。"""
    outgoing = net.outgoing.get(node, [])
    if incoming_arc is None:
        return list(outgoing)
    return [arc_id for arc_id in outgoing if net.turn_allowed.get((incoming_arc, arc_id), False)]


def first_fork_arrival(net: Network, path: PathResult, depart_s: float, speed: SpeedModel) -> tuple[float, str]:
    """确定稿：新指令须在开到分叉路口之前发出。

    叉口是转向表允许两条或两条以上出路的顶点。沿本段计划路径，返回到达第一个
    下游叉口的时刻。若路径上没有叉口，工程回退为到达终点时刻（不是场景规则）。
    出发顶点本身若已是叉口，最晚发令取出发时刻：必须在离开该叉口之前发出。
    """
    if not path.arcs:
        return depart_s, "no_arc"
    start_incoming = None
    start_out = legal_outlets(net, path.nodes[0], start_incoming)
    # 出发顶点：不依赖进入弧时，若出弧不少于 2，视为叉口。
    if len(start_out) >= 2:
        return depart_s, "origin_fork"
    t = depart_s
    incoming = None
    # 若路径从某条弧出发，沿途检查每个到达顶点。
    for arc_id in path.arcs:
        arc = net.arcs[arc_id]
        dt = igp_travel_time(t, arc.length_m, lambda tt, a=arc: speed.change_at(a.road_class, tt, a.ident))
        if dt == float("inf"):
            return float("inf"), "unreachable"
        t += dt
        incoming = arc_id
        outlets = legal_outlets(net, arc.head, incoming)
        if len(outlets) >= 2:
            return t, "fork"
    return t, "fallback_next_arrival"
