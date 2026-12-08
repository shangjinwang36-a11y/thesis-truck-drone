"""班前解码与整班仿真。

班前调用必须传入规划车速，不读实现表。
卡车行程走分时最短路；无人机直线飞行，速度不受路况影响。
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field

from .deadline import DeadlineExceeded, _wall, active_limit, check_deadline, pop_cap, push_cap
from .network import launch_legal
from .physics import (
    congestion_epsilon,
    cruise_kwh,
    hover_kwh,
    hover_limit_s,
    igp_travel_time,
    rendezvous_window,
    total_cost,
)
from .plan import Plan, Sortie, Stop, TruckRoute, World
from .routing import PathResult, first_fork_arrival, shortest_path
from .speeds import SpeedModel


@dataclass
class ArcTraversal:
    truck_id: int
    arc_id: int
    t_enter_s: float
    t_leave_s: float
    leg: int


@dataclass
class StopTrace:
    truck_id: int
    customer_id: int | None
    kind: str
    arrival_s: float
    departure_s: float
    latest_departure_s: float
    latest_command_s: float
    window: list[dict] = field(default_factory=list)
    energy_margin_kwh: float | None = None
    stop_index: int | None = None


@dataclass
class SimResult:
    feasible: bool
    violations: list[str]
    cost: float
    raw_cost: float
    truck_km: float
    congestion_km: float
    drone_km: float
    duty_s: float
    energy_kwh: float
    traces: list[StopTrace]
    returns_s: list[float]
    launches: list[dict] = field(default_factory=list)
    truck_violations: dict[int, list[str]] = field(default_factory=dict)
    traversals: list[ArcTraversal] = field(default_factory=list)

    def violation_set(self) -> set[str]:
        return set(self.violations)


def simulate(
    plan: Plan,
    world: World,
    speed: SpeedModel,
    extra_dwell_s: float | None = None,
    leg_bans: dict[tuple[int, int], frozenset[int]] | None = None,
    deadline: float | None = None,
) -> SimResult:
    check_deadline(deadline)
    # 本文方法武装墙钟时，整段仿真（含叉口时刻和弧上重算）都停在本次时限。
    # 未武装时不压上限，快速 ALNS 与仅原站等待的仿真路径不变。
    armed = _wall is not None and deadline is not None
    previous = push_cap(deadline) if armed else None
    try:
        return _simulate_checked(plan, world, speed, extra_dwell_s, leg_bans, deadline)
    finally:
        if armed:
            pop_cap(previous)


def _simulate_checked(
    plan: Plan,
    world: World,
    speed: SpeedModel,
    extra_dwell_s: float | None,
    leg_bans: dict[tuple[int, int], frozenset[int]] | None,
    deadline: float | None,
) -> SimResult:
    extra = world.params.extra_dwell_s if extra_dwell_s is None else extra_dwell_s
    violations: list[str] = []
    seen: list[int] = []
    truck_km = 0.0
    congestion_km = 0.0
    drone_km = 0.0
    duty = 0.0
    energy = 0.0
    traces: list[StopTrace] = []
    returns: list[float] = []
    launches: list[dict] = []
    traversals: list[ArcTraversal] = []
    truck_violations: dict[int, list[str]] = {}
    for route in plan.trucks:
        check_deadline(deadline)
        part = _simulate_truck(
            route, world, speed, extra, None if leg_bans is None else leg_bans, deadline
        )
        truck_violations[route.truck_id] = list(part["violations"])
        violations.extend(part["violations"])
        seen.extend(part["served"])
        truck_km += part["truck_m"] / 1000.0
        congestion_km += part["congestion_m"] / 1000.0
        drone_km += part["drone_m"] / 1000.0
        duty += part["duty"]
        energy += part["energy"]
        traces.extend(part["traces"])
        returns.append(part["duty"])
        launches.extend(part["launches"])
        traversals.extend(part.get("traversals", []))
    expected = set(world.customers)
    got = seen
    if len(got) != len(set(got)):
        violations.append("double_served")
    if set(got) != expected:
        missing = expected - set(got)
        extra_ids = set(got) - expected
        if missing:
            violations.append("unserved_customer")
        if extra_ids:
            violations.append("unknown_customer")
    # 跨车：航次客户必须属于该车，接机点必须是该车停靠。
    owner = {}
    for route in plan.trucks:
        for cid in route.assigned_customers():
            if cid in owner:
                violations.append("cross_truck")
            owner[cid] = route.truck_id
        stop_ids = {s.customer_id for s in route.stops}
        for sortie in route.sorties:
            if any(owner.get(c) not in (None, route.truck_id) for c in sortie.customers):
                violations.append("cross_truck")
            if sortie.recovery_index < 0 or sortie.recovery_index >= len(route.stops):
                violations.append("cross_truck")
            elif route.stops[sortie.recovery_index].customer_id not in stop_ids:
                violations.append("cross_truck")
    feasible = not violations
    raw = total_cost(truck_km, congestion_km, duty, energy, world.params)
    if not feasible or any(item != item or item == float("inf") for item in (truck_km, congestion_km, drone_km, duty, energy, raw)):
        penalty = 1_000_000.0 * max(1, len(set(violations)))
        cost = (0.0 if raw != raw or raw == float("inf") else raw) + penalty
        if raw != raw or raw == float("inf"):
            raw = cost
    else:
        cost = raw
    return SimResult(
        feasible, _stable(violations), cost, raw if raw == raw else cost,
        truck_km, congestion_km, drone_km, duty, energy, traces, returns, launches,
        truck_violations,
        traversals,
    )


def _stable(items: list[str]) -> list[str]:
    return sorted(set(items))


def _simulate_truck(route: TruckRoute, world: World, speed: SpeedModel, extra: float, leg_bans, deadline: float | None = None) -> dict:
    p = world.params
    net = world.network
    violations: list[str] = []
    served: list[int] = []
    for stop in route.stops:
        if stop.ground:
            served.append(stop.customer_id)
    for sortie in route.sorties:
        served.extend(sortie.customers)
        mass = sum(world.mass(c) for c in sortie.customers)
        if mass - p.drone_kg > 1e-9:
            violations.append("drone_payload")
        arc = net.arcs.get(sortie.launch_arc)
        if arc is None or not launch_legal(sortie.launch_mileage, arc.length_m):
            violations.append("launch_mileage")
        if not 0 <= sortie.drone_slot < p.drones_per_truck:
            violations.append("drone_slot")
        if not 0 <= sortie.recovery_index < len(route.stops):
            violations.append("recovery_stop")
        elif route.stops[sortie.recovery_index].customer_id not in world.customers:
            violations.append("recovery_stop")
        elif sortie.launch_leg > sortie.recovery_index:
            violations.append("launch_after_recovery")
    if sum(world.mass(c) for c in served) - p.truck_kg > 1e-9:
        violations.append("truck_capacity")

    energy = [p.battery_kwh for _ in range(p.drones_per_truck)]
    onboard = [True for _ in range(p.drones_per_truck)]
    spares = p.spare_batteries
    pad: list[tuple[float, float]] = []
    truck_m = 0.0
    congestion_m = 0.0
    used = 0.0
    _DRIVE_DRONE_M[id(route)] = 0.0
    _DRIVE_ENERGY[id(route)] = 0.0
    traces: list[StopTrace] = []
    pending: dict[int, dict] = {}
    command_clock = 0.0
    launch_log: list[dict] = []
    traversals: list[ArcTraversal] = []

    def occupy(a: float, b: float) -> bool:
        for left, right in pad:
            if a < right - 1e-6 and b > left + 1e-6:
                return False
        pad.append((a, b))
        return True

    def departing(arrival: float, stop: Stop | None, next_leg: int, kind: str) -> float:
        nonlocal spares, used, command_clock
        launches = [s for s in route.sorties if s.launch_leg == next_leg]
        recs = []
        if stop is not None:
            recs = [s for s in route.sorties if s.recovery_index == route.stops.index(stop)]
        n_ground = 1 if stop is not None and stop.ground else 0
        n_swap = sum(1 for s in launches if s.swap_before)
        n_prep = len(launches)
        n_rec = len(recs)
        # 确定稿 2.4：g 只是本站地面送货。接机、换电、备飞另计且互不重叠。
        g = n_ground * p.ground_s
        d_bar = arrival + g + extra
        cursor = arrival + g
        windows = []
        order = sorted(recs, key=lambda s: pending.get(id(s), {}).get("arrival", float("inf")))
        # 显式顺序写在 waits 之外：按到达时刻。调用方若交换了列表顺序，用列表顺序。
        if stop is not None and getattr(stop, "_recovery_order", None):
            rank = {slot: i for i, slot in enumerate(stop._recovery_order)}
            order.sort(key=lambda s: rank.get(s.drone_slot, 0))
        margins: list[float] = []
        done_rec = 0
        done_swap = 0
        for sortie in order:
            info = pending.get(id(sortie))
            if info is None:
                violations.append("drone_not_recovered")
                continue
            drone_arr = info["arrival"]
            # 飞段已经飞完。E0 在此刻只剩接机耗电；等待由 W 单独限制。
            e0 = hover_kwh(p.recovery_s, 0.0, p)
            hover_budget = hover_limit_s(info["energy"], e0, p)
            lower, upper, _ = rendezvous_window(
                arrival, g, drone_arr, extra, p.recovery_s, hover_budget
            )
            # 同一司机上，接机不能与已经排上的地面服务或其他接机重叠。
            start = max(cursor, drone_arr, lower)
            if lower - upper > 1e-6 or start - upper > 1e-6:
                violations.append("window")
            wait = max(0.0, start - drone_arr)
            e_wait = hover_kwh(wait, 0.0, p)
            e_rec = e0
            if not occupy(start, start + p.recovery_s):
                violations.append("operation_pad")
            energy[sortie.drone_slot] = info["energy"] - e_wait - e_rec
            used += e_wait + e_rec
            if energy[sortie.drone_slot] + 1e-9 < p.reserve_kwh:
                violations.append("energy_reserve")
            margins.append(energy[sortie.drone_slot] - p.reserve_kwh)
            onboard[sortie.drone_slot] = True
            windows.append(
                {
                    "drone_slot": sortie.drone_slot,
                    "L": lower,
                    "U": upper,
                    "r": start,
                    "latest_departure": d_bar,
                    "drone_arrival": drone_arr,
                    "W": hover_budget,
                    "g": g,
                    "sigma": p.recovery_s,
                }
            )
            cursor = start + p.recovery_s
            done_rec += 1
            pending.pop(id(sortie), None)
        for sortie in launches:
            if sortie.swap_before:
                if spares <= 0 or not onboard[sortie.drone_slot]:
                    violations.append("battery_swap")
                else:
                    spares -= 1
                    energy[sortie.drone_slot] = p.battery_kwh
                    cursor += p.swap_s
                    done_swap += 1
        if n_prep:
            cursor += n_prep * p.preflight_s
        # 额外等待按停靠下标记录：同一客户折返停靠互不影响。车场出发为 -1。
        key = -1 if stop is None else next_leg - 1
        planned = float(route.waits.get(key, 0.0))
        # 120 秒是地面送货、接机、换电、备飞之外的额外停靠上限。
        operation_s = g + done_rec * p.recovery_s + done_swap * p.swap_s + n_prep * p.preflight_s
        idle_so_far = cursor - arrival - operation_s
        room = extra - idle_so_far
        if idle_so_far - extra > 1e-6 or planned - max(0.0, room) > 1e-6:
            violations.append("dwell")
        planned = min(max(0.0, planned), max(0.0, room))
        cursor += planned
        dwell_cap = arrival + operation_s + extra
        if cursor - dwell_cap > 1e-6:
            violations.append("dwell")
        traces.append(
            StopTrace(
                route.truck_id,
                None if stop is None else stop.customer_id,
                kind,
                arrival,
                cursor,
                d_bar,
                command_clock,
                windows,
                min(margins) if margins else None,
                None if stop is None else key,
            )
        )
        command_clock = cursor
        return cursor

    t = departing(0.0, None, 0, "depot_out")
    node = world.depot_node
    for index, stop in enumerate(route.stops):
        if t == float("inf"):
            break
        depart_t = t
        t, node, step_m, step_w, path = _drive(
            route, world, speed, node, world.customers[stop.customer_id].node,
            index, t, energy, onboard, pad, pending, violations, launch_log,
            traversals,
            _bans(leg_bans, route.truck_id, index, route),
            deadline,
        )
        truck_m += step_m
        congestion_m += step_w
        _stamp_command_time(traces, world, path, depart_t, speed)
        if t == float("inf"):
            break
        t = departing(t, stop, index + 1, "customer")
    if t < float("inf"):
        depart_t = t
        t, node, step_m, step_w, path = _drive(
            route, world, speed, node, world.depot_node, len(route.stops),
            t, energy, onboard, pad, pending, violations, launch_log,
            traversals,
            _bans(leg_bans, route.truck_id, len(route.stops), route),
            deadline,
        )
        truck_m += step_m
        congestion_m += step_w
        _stamp_command_time(traces, world, path, depart_t, speed)
    if pending or any(not flag for flag in onboard):
        violations.append("drone_not_recovered")
    if t > p.horizon_s + 1e-6:
        violations.append("horizon")
    traces.append(StopTrace(route.truck_id, None, "depot_in", t, t, t, command_clock, []))
    return {
        "violations": violations,
        "served": served,
        "truck_m": truck_m,
        "congestion_m": congestion_m,
        "drone_m": _DRIVE_DRONE_M.get(id(route), 0.0),
        "duty": t if t < float("inf") else p.horizon_s,
        "energy": used + _DRIVE_ENERGY.get(id(route), 0.0),
        "traces": traces,
        "launches": launch_log,
        "traversals": traversals,
    }


def _bans(leg_bans, truck_id: int, leg: int, route=None) -> frozenset[int]:
    """本段禁弧 = 调用方临时禁弧 ∪ 计划里为这一段保存的禁弧（在线换路后保留）。"""
    merged = set()
    if leg_bans:
        merged |= set(leg_bans.get((truck_id, leg), frozenset()))
    stored = getattr(route, "leg_bans", None) if route is not None else None
    if stored:
        merged |= set(stored.get(leg, ()))
    return frozenset(merged)


# 航次飞行电量与里程由 _drive 写入，避免在返回结构里层层传递。
_DRIVE_DRONE_M: dict[int, float] = {}
_DRIVE_ENERGY: dict[int, float] = {}


def _stamp_command_time(traces: list[StopTrace], world, path: PathResult, depart_s: float, speed) -> None:
    """把上一个停靠的最晚发令时刻写成到达第一个下游叉口的时刻。

    确定稿：新指令须在开到分叉路口之前发出；叉口是转向表允许两条或以上出路的顶点。
    出发顶点本身已是叉口时，必须在离开前发令，故取本站离站时刻。
    该路径上没有叉口时，工程回退为到达下一站时刻（不是场景规则）。
    """
    if not traces:
        return
    when, _reason = first_fork_arrival(world.network, path, depart_s, speed)
    traces[-1].latest_command_s = when


def _drive(route, world, speed, origin, dest, leg, t, energy, onboard, pad, pending, violations, launch_log, traversals, banned, deadline: float | None = None):
    if t == float("inf"):
        return t, origin, 0.0, 0.0, PathResult((origin,), (), 0.0, 0.0)
    check_deadline(deadline)
    path = shortest_path(world.network, origin, dest, t, speed, banned or None, deadline=deadline)
    if not path.ok:
        violations.append("unreachable")
        return float("inf"), origin, 0.0, 0.0, path
    if traversals is not None:
        _record_traversals(world, path, t, speed, route.truck_id, leg, traversals)
    launches = [s for s in route.sorties if s.launch_leg == leg]
    located = []
    for sortie in launches:
        offset = _offset(world, path, sortie)
        if offset is None:
            violations.append("launch_not_on_path")
            continue
        located.append((offset, sortie))
    located.sort(key=lambda item: item[0])
    cursor_t = t
    cursor_m = 0.0
    truck_m = 0.0
    congestion_m = 0.0
    launch_at = {id(s): off for off, s in located}
    consumed = 0.0
    arc_prefix = 0.0
    pieces = []
    for arc_id in path.arcs:
        arc = world.network.arcs[arc_id]
        pieces.append((arc_id, arc_prefix, arc_prefix + arc.length_m))
        arc_prefix += arc.length_m
    total_m = path.distance_m
    events = sorted(located, key=lambda item: item[0])
    for offset, sortie in events:
        dist = offset - cursor_m
        dt, weighted = _igp_distance_time(world, path, cursor_m, dist, cursor_t, speed)
        cursor_t += dt
        cursor_m = offset
        truck_m += dist
        congestion_m += weighted
        _launch(route, world, sortie, cursor_t, energy, onboard, pad, pending, violations, launch_log)
        consumed += _last_flight_energy
    dist = total_m - cursor_m
    if dist > 1e-8:
        dt, weighted = _igp_distance_time(world, path, cursor_m, dist, cursor_t, speed)
        cursor_t += dt
        truck_m += dist
        congestion_m += weighted
    _DRIVE_ENERGY[id(route)] = _DRIVE_ENERGY.get(id(route), 0.0) + consumed
    return cursor_t, dest, truck_m, congestion_m, path


_last_flight_energy = 0.0


def _record_traversals(world, path: PathResult, t: float, speed: SpeedModel, truck_id: int, leg: int, traversals: list[ArcTraversal]) -> None:
    cursor_t = t
    cursor_m = 0.0
    for arc_id in path.arcs:
        arc = world.network.arcs[arc_id]
        dt, _weighted = _igp_distance_time(world, path, cursor_m, arc.length_m, cursor_t, speed)
        if dt == float("inf"):
            return
        traversals.append(ArcTraversal(truck_id, arc_id, cursor_t, cursor_t + dt, leg))
        cursor_t += dt
        cursor_m += arc.length_m


def _offset(world: World, path: PathResult, sortie: Sortie) -> float | None:
    walked = 0.0
    for arc_id in path.arcs:
        arc = world.network.arcs[arc_id]
        if arc_id == sortie.launch_arc and launch_legal(sortie.launch_mileage, arc.length_m):
            return walked + sortie.launch_mileage
        walked += arc.length_m
    return None


def _igp_distance_time(world, path: PathResult, start_m: float, dist: float, t: float, speed: SpeedModel):
    """沿弧序列走 dist 米。返回 (IGP 时间, 拥堵加权里程)。"""
    if dist <= 1e-9:
        return 0.0, 0.0
    remain = dist
    cursor = 0.0
    tt = t
    weighted = 0.0
    for arc_id in path.arcs:
        arc = world.network.arcs[arc_id]
        nxt = cursor + arc.length_m
        if nxt <= start_m + 1e-9:
            cursor = nxt
            continue
        local_from = max(0.0, start_m - cursor)
        usable = arc.length_m - local_from
        take = min(usable, remain)
        dt, piece = _weighted_piece(world, arc, tt, take, speed)
        if dt == float("inf"):
            return dt, 0.0
        tt += dt
        weighted += piece
        remain -= take
        cursor = nxt
        if remain <= 1e-8:
            break
    return tt - t, weighted


def _weighted_piece(world, arc, t: float, distance: float, speed: SpeedModel):
    """按 IGP 分段累计 ε·里程。基准 β=0 时 ε=1，加权里程等于实际里程。"""
    if distance <= 1e-12:
        return 0.0, 0.0
    p = world.params
    v0 = p.arterial_mps if arc.road_class == "arterial" else p.branch_mps
    remain = distance
    elapsed = 0.0
    weighted = 0.0
    tt = t
    limit = active_limit()
    for _ in range(100000):
        if limit is not None and time.perf_counter() >= limit:
            raise DeadlineExceeded()
        change = speed.change_at(arc.road_class, tt, arc.ident)
        v = change.speed_mps
        if v <= 1e-12:
            return float("inf"), 0.0
        horizon = change.next_t if change.next_t > tt else tt + 1e-6
        room = v * (horizon - tt)
        take = remain if room >= remain - 1e-9 else room
        elapsed += take / v
        weighted += take * congestion_epsilon(v, v0, p.congestion_beta)
        remain -= take
        tt += take / v
        if remain <= 1e-8:
            return elapsed, weighted
    return float("inf"), 0.0


def _launch(route, world, sortie, t_sep, energy, onboard, pad, pending, violations, launch_log) -> None:
    global _last_flight_energy
    p = world.params
    slot = sortie.drone_slot
    _last_flight_energy = 0.0
    if not onboard[slot]:
        violations.append("drone_busy")
        return
    if not 0 <= sortie.recovery_index < len(route.stops):
        # 越界只记违规、不抛异常；也不把接机改到车场或路段中途。
        violations.append("recovery_stop")
        return
    if route.stops[sortie.recovery_index].customer_id not in world.customers:
        # 停靠表里若不是已知客户点，同样不可行，不能当成一次合法接机。
        violations.append("recovery_stop")
        return
    customers = [world.customers[c] for c in sortie.customers]
    mass = sum(c.mass_kg for c in customers)
    if mass - p.drone_kg > 1e-9:
        violations.append("drone_payload")
    e = hover_kwh(p.takeoff_s, mass, p)
    if not _occupy(pad, t_sep - p.takeoff_s, t_sep):
        violations.append("operation_pad")
    if energy[slot] - e < -1e-9:
        violations.append("energy_reserve")
    energy[slot] -= e
    pos = world.network.point_on_arc(sortie.launch_arc, sortie.launch_mileage)
    t = t_sep
    flown = 0.0
    for cust in customers:
        dist = _hypot(pos, (cust.x, cust.y))
        e_leg = cruise_kwh(dist, mass, p)
        e_hov = hover_kwh(p.drone_delivery_s, mass, p)
        energy[slot] -= e_leg + e_hov
        e += e_leg + e_hov
        t += dist / p.drone_mps + p.drone_delivery_s
        flown += dist
        mass -= cust.mass_kg
        pos = (cust.x, cust.y)
        if energy[slot] < -1e-6:
            violations.append("energy_reserve")
    recovery_customer = route.stops[sortie.recovery_index].customer_id
    # 接机点就是客户点：用接入点坐标，与投递同一个几何点。
    rec_cust = world.customers[recovery_customer]
    rec_xy = (rec_cust.x, rec_cust.y)
    dist = _hypot(pos, rec_xy)
    e_leg = cruise_kwh(dist, mass, p)
    energy[slot] -= e_leg
    e += e_leg
    t += dist / p.drone_mps
    flown += dist
    if abs(mass) > 1e-6:
        violations.append("payload_not_empty")
    onboard[slot] = False
    pending[id(sortie)] = {"arrival": t, "energy": energy[slot], "distance": flown}
    launch_log.append(
        {
            "truck_id": route.truck_id,
            "drone_slot": slot,
            "t_sep": t_sep,
            "arc": sortie.launch_arc,
            "mileage": sortie.launch_mileage,
            "customers": list(sortie.customers),
        }
    )
    _DRIVE_DRONE_M[id(route)] = _DRIVE_DRONE_M.get(id(route), 0.0) + flown
    _last_flight_energy = e
    if energy[slot] < -1e-6:
        violations.append("energy_reserve")


def _occupy(pad, a, b) -> bool:
    for left, right in pad:
        if a < right - 1e-6 and b > left + 1e-6:
            return False
    pad.append((a, b))
    return True


def _hypot(a, b) -> float:
    return ((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2) ** 0.5


def reset_sim_state() -> None:
    _DRIVE_DRONE_M.clear()
    _DRIVE_ENERGY.clear()
