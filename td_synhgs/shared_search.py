"""各比较臂共用的班前搜索层。

航次保留与重绑、路网米制破坏/插入、卡车–无人机联合重建、平台后的结构重启
都在这里。TD-SynHGS、Fan-Q、Q-original、ALNS-AW、SA 默认都调用这些函数。
某一臂关掉其中一项时，必须在该臂的协议字符串和实验标签里写明。

选择压力、交叉、邻域调度和种群结构不在本文件。那些是 TD-SynHGS 的专属核。
"""
from __future__ import annotations

from copy import deepcopy
from dataclasses import replace
from heapq import heappop, heappush
from math import inf
from random import Random

from .construct import _rebind_sorties, intensify_sorties
from .deadline import check_deadline
from .network import launch_legal
from .plan import Plan, Sortie, Stop, TruckRoute
from .simulate import simulate


_ROAD_CACHE: dict[int, dict] = {}


def road_meters(world, deadline):
    """转弯可行的最短路长度，单位米。同一世界只算一次。"""
    key = id(world)
    cached = _ROAD_CACHE.get(key)
    if cached is not None:
        return cached
    net = world.network
    nodes = {0: world.depot_node, **{c: v.node for c, v in world.customers.items()}}
    settled_from = {}
    for source in set(nodes.values()):
        check_deadline(deadline)
        heap = [(0.0, source, -1)]
        best = {}
        settled = {}
        while heap:
            meters, node, previous = heappop(heap)
            if previous in best:
                continue
            best[previous] = meters
            settled.setdefault(node, meters)
            for arc_id in net.outgoing.get(node, ()):
                if arc_id not in best and (previous == -1 or net.turn_allowed.get((previous, arc_id), False)):
                    arc = net.arcs[arc_id]
                    heappush(heap, (meters + arc.length_m, arc.head, arc_id))
        settled_from[source] = settled
    table = {a: {b: settled_from[na].get(nb, inf) for b, nb in nodes.items()} for a, na in nodes.items()}
    if len(_ROAD_CACHE) > 8:
        _ROAD_CACHE.pop(next(iter(_ROAD_CACHE)))
    _ROAD_CACHE[key] = table
    return table


def flight_keys(plan) -> frozenset:
    keys = []
    for route in plan.trucks:
        for flight in route.sorties:
            if 0 <= flight.recovery_index < len(route.stops):
                keys.append((
                    route.truck_id,
                    tuple(flight.customers),
                    route.stops[flight.recovery_index].customer_id,
                ))
    return frozenset(keys)


def _slots_overlap(flights) -> bool:
    for index, flight in enumerate(flights):
        for other in flights[index + 1:]:
            if other.drone_slot != flight.drone_slot:
                continue
            if not (flight.recovery_index < other.launch_leg or other.recovery_index < flight.launch_leg):
                return True
    return False


def structural_faults(plan, world) -> list[str]:
    """进最短路之前就能判定的非法几何。这些方案仿真也不可行。"""
    faults: list[str] = []
    assigned = [c for truck in plan.trucks for c in truck.assigned_customers()]
    if len(assigned) != len(world.customers) or set(assigned) != set(world.customers):
        faults.append("assignment")
    params = world.params
    net = world.network
    for route in plan.trucks:
        if _slots_overlap(route.sorties):
            faults.append("drone_busy")
        for flight in route.sorties:
            if sum(world.mass(c) for c in flight.customers) - params.drone_kg > 1e-9:
                faults.append("drone_payload")
            if not 0 <= flight.drone_slot < params.drones_per_truck:
                faults.append("drone_slot")
            if not 0 <= flight.recovery_index < len(route.stops):
                faults.append("recovery_stop")
            elif route.stops[flight.recovery_index].customer_id not in world.customers:
                faults.append("recovery_stop")
            if flight.launch_leg > flight.recovery_index:
                faults.append("launch_after_recovery")
            arc = net.arcs.get(flight.launch_arc)
            if arc is None or not launch_legal(flight.launch_mileage, arc.length_m):
                faults.append("launch_mileage")
    return faults


def should_skip_simulation(plan, world, keep_flights=()) -> bool:
    """保留键被拆掉，或几何已经非法：调用方不应再仿真这一试探。"""
    if keep_flights and not set(keep_flights) <= flight_keys(plan):
        return True
    return bool(structural_faults(plan, world))


def _slots_fit(chosen, flight, slots) -> bool:
    if not 0 <= flight.drone_slot < slots:
        return False
    for other in chosen:
        if other.drone_slot != flight.drone_slot:
            continue
        if not (flight.recovery_index < other.launch_leg or other.recovery_index < flight.launch_leg):
            return False
    return True


def retain_sorties(template, sequences, world, speed, deadline):
    """客户和接机点仍在同一条新路线上的航次予以保留，放飞弧重绑。

    编码后的整条路线若与模板一致，整车复制。绑不上的航次丢掉，不把非法几何送进仿真。
    """
    from .hgs import _sequences

    encoded = _sequences(template)
    trucks = []
    slots = world.params.drones_per_truck
    limit = world.params.drone_kg
    for index, seq in enumerate(sequences):
        seq = tuple(seq)
        if index < len(encoded) and seq == tuple(encoded[index]):
            trucks.append(deepcopy(template.trucks[index]))
            continue
        present = set(seq)
        candidates = []
        for route in template.trucks:
            for flight in route.sorties:
                if not flight.customers or not set(flight.customers) <= present:
                    continue
                if not 0 <= flight.recovery_index < len(route.stops):
                    continue
                host = route.stops[flight.recovery_index].customer_id
                if host not in present or host in flight.customers:
                    continue
                if sum(world.mass(c) for c in flight.customers) > limit + 1e-9:
                    continue
                candidates.append((flight, host))
        candidates.sort(key=lambda item: (-len(item[0].customers), item[0].customers))
        used: set[int] = set()
        hosts: set[int] = set()
        chosen = []
        for flight, host in candidates:
            if host in used or any(c in used or c in hosts or c == host for c in flight.customers):
                continue
            used.update(flight.customers)
            hosts.add(host)
            chosen.append((flight, host))
        ground = [cid for cid in seq if cid not in used]
        if not ground or not chosen:
            trucks.append(TruckRoute(template.trucks[index].truck_id, [Stop(cid, True) for cid in seq], []))
            continue
        position = {cid: i for i, cid in enumerate(ground)}
        flights = []
        for flight, host in chosen:
            recovery = position[host]
            launch = min(max(0, flight.launch_leg), recovery)
            proposal = Sortie(
                flight.drone_slot, list(flight.customers), launch, flight.launch_arc,
                flight.launch_mileage, recovery, flight.swap_before,
            )
            if _slots_fit(flights, proposal, slots):
                flights.append(proposal)
        stops = [Stop(cid, True) for cid in ground]
        rebound = _rebind_sorties(world, stops, flights, speed, deadline) if flights else None
        if rebound is None:
            trucks.append(TruckRoute(template.trucks[index].truck_id, [Stop(cid, True) for cid in seq], []))
        else:
            trucks.append(TruckRoute(template.trucks[index].truck_id, stops, rebound))
    return Plan(template.method, template.instance, template.seed, trucks)


def rebind_plan(plan, world, speed, deadline=None):
    """按当前路网重绑已有航次的放飞弧。各臂在读入同一起点后都先走这一步。"""
    trucks = []
    for route in plan.trucks:
        check_deadline(deadline)
        rebound = _rebind_sorties(world, route.stops, route.sorties, speed, deadline)
        trucks.append(route if rebound is None else replace(route, sorties=rebound))
    return Plan(plan.method, plan.instance, plan.seed, trucks)


def _meter(table, a, b) -> float:
    return table.get(a, {}).get(b, inf)


def joint_rebuild(plan, world, speed, rng: Random, deadline, *, remove: int = 1, keep_sorties: bool = True):
    """从各车序列里抽出若干客户，按路网米制遗憾插入，再按需要保留航次。

    remove 由调用方的调度决定。本函数不选择种群，也不改各臂的接受规则。
    """
    from .hgs import _from_sequences, _sequences

    sequences = [list(seq) for seq in _sequences(plan)]
    flat = [cid for seq in sequences for cid in seq]
    if remove <= 0 or len(flat) < 2:
        return plan
    check_deadline(deadline)
    meters = road_meters(world, deadline)
    count = min(int(remove), len(flat) - 1)
    scored = []
    for seq in sequences:
        ring = [0, *seq, 0]
        for index, cid in enumerate(seq):
            detour = _meter(meters, ring[index], cid) + _meter(meters, cid, ring[index + 2]) - _meter(meters, ring[index], ring[index + 2])
            scored.append((detour, cid))
    scored.sort(reverse=True)
    pool = [cid for _, cid in scored[:max(count * 3, count)]]
    removed: list[int] = []
    while len(removed) < count and pool:
        cid = pool.pop(rng.randrange(len(pool)))
        if cid not in removed:
            removed.append(cid)
    removed_set = set(removed)
    sequences = [[cid for cid in seq if cid not in removed_set] for seq in sequences]
    pending = list(removed)
    while pending:
        check_deadline(deadline)
        choice = None
        for cid in pending:
            options = []
            for route_index, seq in enumerate(sequences):
                for index, (left, right) in enumerate(zip([0, *seq], [*seq, 0])):
                    delta = _meter(meters, left, cid) + _meter(meters, cid, right) - _meter(meters, left, right)
                    options.append((delta, route_index, index))
            options.sort()
            if not options:
                continue
            regret = options[0][0] - (options[1][0] if len(options) > 1 else options[0][0])
            item = (-regret, options[0][0], cid, options[0][1], options[0][2])
            if choice is None or item < choice:
                choice = item
        if choice is None:
            break
        _, _, cid, route_index, index = choice
        sequences[route_index].insert(index, cid)
        pending.remove(cid)
    if keep_sorties:
        return retain_sorties(plan, sequences, world, speed, deadline)
    return _from_sequences(plan, sequences)


def structural_restart(plan, world, speed, deadline, rng: Random, *, keep_sorties: bool = True):
    """打散约两成客户，联合重建后再做有限次航次强化。档案是否接受由仿真观察器决定。"""
    from .hgs import _sequences

    size = sum(len(seq) for seq in _sequences(plan))
    remove = max(2, size // 5)
    rebuilt = joint_rebuild(plan, world, speed, rng, deadline, remove=remove, keep_sorties=keep_sorties)
    kept = flight_keys(rebuilt) if keep_sorties else ()
    rebuilt = intensify_sorties(
        rebuilt, world, rng, deadline=deadline, max_evals=40, keep_flights=kept,
    )
    scored = simulate(rebuilt, world, speed, deadline=deadline)
    meta = dict(remove=remove, keep_sorties=bool(keep_sorties), feasible=bool(scored.feasible), cost=scored.raw_cost)
    return rebuilt, scored, meta


