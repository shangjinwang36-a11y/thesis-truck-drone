"""KCF：动证书融合。已被撤下，不再是本文方法。

动证书是 Basch、Guibas、Hershberger 1999 年的 kinetic data structure：
给每个正在成立的关系一张证书，算出它失效的时刻，放进事件队列，
最早失效的那一张先修。Or-opt 是 Or 1976 年的路线移动：从路线上取下
一段连续客户，再插回另一个空隙。

拍卖加遗传已经用于车机协同配送，黄金分割已经用于卡车和无人机的动态会合点，
关键路径已经用于多访问无人机的时刻表，所以这些配对不再当作本文方法。

这里的证书不是几何点在动，而是会合关系在动。卡车速度按钟点分段：
同一段路，慢时段开得久，无人机赶得上；跨进快时段，卡车时间变短，证书失效。
事件队列只报最早失效的那一张。Or-opt 只挪这张证书点名的客户，
插到仍赶在失效时刻之前出发的最晚空隙。然后按新时钟重算全部证书。

没有分段车速，证书不会在时段边界失效，事件队列是空的。
没有 Or-opt，证书只能被删掉，路线不会为了保住慢时段而改。
"""
from __future__ import annotations

from random import Random
from time import perf_counter

from .aerial_insert import improve_air_insertions
from .construct import _peel_at, build_plan
from .deadline import DeadlineExceeded, check_deadline
from .hgs import _deadline_stub, _empty_plan, _evaluate
from .physics import range_m
from .plan import Plan, Stop, TruckRoute
from .rendezvous import igp_rendezvous_holds, open_contract_value, truck_seconds
from .search_budget import SearchRecord, Stage, spend_search_budget
from .shared_search import rebind_plan, road_meters
from .speeds import SpeedModel


def or_opt(order, start: int, length: int, dest: int) -> list:
    """取下 order[start:start+length]，插到剩余序列的 dest 之前。"""
    if length < 1 or start < 0 or start + length > len(order):
        return list(order)
    segment = list(order[start:start + length])
    rest = list(order[:start]) + list(order[start + length:])
    dest = max(0, min(int(dest), len(rest)))
    return rest[:dest] + segment + rest[dest:]


def next_factor_change(params, t_s: float) -> float | None:
    """下一次车速系数改变的时刻。十分钟格子本身不改变系数。"""
    for _start, end, _factor in params.speed_factors:
        if _start <= t_s < end:
            return end
    return None


def certificate_failure(depart_s, gap_m, drone_m, speed, params, deliveries: int = 1):
    """这张会合证书失效的出发时刻。

    现在已经赶不上，失效时刻就是 depart_s。
    现在赶得上，就走到下一个车速系数边界再检查。
    一直到班次结束都赶得上，返回 None。
    """
    def holds(t_s: float) -> bool:
        return igp_rendezvous_holds(gap_m, drone_m, t_s, speed, params, deliveries)

    if not holds(depart_s):
        return depart_s
    t_s = depart_s
    for _step in range(len(params.speed_factors) + 1):
        nxt = next_factor_change(params, t_s)
        if nxt is None or nxt <= t_s + 1e-9 or nxt >= params.horizon_s:
            return None
        if not holds(nxt):
            return nxt
        t_s = nxt
    return None


def _road(table, left: int, right: int) -> float:
    return table.get(left, {}).get(right, float("inf"))


def _straight(world, left: int, right: int) -> float:
    if left == 0:
        ax, ay = world.depot_xy
    else:
        node = world.customers[left]
        ax, ay = node.x, node.y
    if right == 0:
        bx, by = world.depot_xy
    else:
        node = world.customers[right]
        bx, by = node.x, node.y
    return ((ax - bx) ** 2 + (ay - by) ** 2) ** 0.5


def _clocks(order, world, speed, meters):
    clock = 0.0
    prev = 0
    found = {0: 0.0}
    for cid in order:
        dist = _road(meters, prev, cid)
        if dist < float("inf"):
            clock += truck_seconds(dist, clock, speed)
        clock += world.params.ground_s
        found[cid] = clock
        prev = cid
    return found


def _gap_meters(order, launch_after, recovery, meters) -> float:
    if recovery not in order:
        return float("inf")
    begin = 0 if launch_after not in order else order.index(launch_after)
    end = order.index(recovery)
    if begin >= end:
        return _road(meters, launch_after, recovery)
    total = 0.0
    prev = launch_after
    for cid in order[begin + (0 if launch_after not in order else 1): end + 1]:
        leg = _road(meters, prev, cid)
        if leg >= float("inf"):
            return float("inf")
        total += leg
        prev = cid
    return total


class KineticFusion:
    def __init__(self, world, seed, start=None, method_name=None):
        self.world = world
        self.start = start
        self.method = method_name or "KCF"
        self.rng = Random(seed)
        self.record = SearchRecord()
        self.current = None
        self.routes = []
        self.held = {}
        self.seen = set()
        self.events = 0
        self.repairs = 0
        self.keep_sorties = True
        self.distance = "road"
        self.use_joint = True
        self.use_restart = True
        self.use_rendezvous = True
        self.refine_departures = True
        self.joint_calls = 0
        self.shared_restarts = 0

    def shared_layer(self) -> dict:
        return dict(
            retain=bool(self.keep_sorties),
            road_insertion=self.distance == "road",
            joint_rebuild=bool(self.use_joint),
            structural_restart=bool(self.use_restart),
            rendezvous=bool(self.use_rendezvous),
        )

    def advance(self, world, seconds):
        self.world = world
        return spend_search_budget(self, world, seconds)

    def _advance_stage(self, world, stop, main_only):
        seconds = max(0.0, stop - perf_counter())
        speed = SpeedModel(world.params)
        stage = Stage(
            self.record, world, speed, seconds, True, stop=stop, main_only=main_only,
            keep_sorties=False, refine=self.refine_departures is not None,
        )
        interrupted = False
        with stage.observing():
            try:
                self._initial_routes(world, speed, stage.main_end)
                meters = road_meters(world, stage.main_end)
                self._note(self._plan_from(self.routes, self.held, world, speed, stage.main_end), world, speed, stage.main_end)
                while perf_counter() < stage.main_end:
                    check_deadline(stage.main_end)
                    self._step(world, speed, meters, stage.main_end)
            except DeadlineExceeded:
                interrupted = perf_counter() < stage.main_end
            if not main_only:
                stage.polish(
                    lambda plan, result, host, spd, until: improve_air_insertions(
                        plan, result, host, spd, until, keep=False,
                    ),
                    self.record.best,
                )
        if self.record.best is not None:
            self.record.best.plan.method = self.method
            return self.record.best, interrupted
        if self.current is not None and self.current.result.feasible:
            self.current.plan.method = self.method
            return self.current, interrupted
        return _deadline_stub(_empty_plan(world, self.method), self.method), interrupted

    def _initial_routes(self, world, speed, deadline):
        if self.start is not None:
            prepared = rebind_plan(self.start, world, speed, deadline)
        else:
            prepared = build_plan(world, self.method, self.rng, peel=False, deadline=deadline)
        routes = []
        seen = set()
        for truck in prepared.trucks:
            order = []
            for stop in truck.stops:
                if stop.customer_id not in seen:
                    order.append(stop.customer_id)
                    seen.add(stop.customer_id)
            for sortie in truck.sorties:
                for cid in sortie.customers:
                    if cid not in seen:
                        order.append(cid)
                        seen.add(cid)
            routes.append(order)
        while len(routes) < world.n_trucks:
            routes.append([])
        for cid in world.customers:
            if cid not in seen:
                routes[0].append(cid)
        self.routes = routes[: world.n_trucks]
        self.held = {}
        self.seen = set()

    def _note(self, plan, world, speed, deadline) -> bool:
        if plan is None:
            return False
        ind = _evaluate(plan, world, speed, self.method, deadline)
        self.joint_calls += 1
        if ind.result.feasible and (self.current is None or ind.result.raw_cost < self.current.result.raw_cost - 1e-9):
            self.current = ind
            return True
        return False

    def _step(self, world, speed, meters, deadline):
        event = self._next_event(world, speed, meters)
        self.events += 1
        if event is None:
            self.seen.clear()
            self._slide(world)
            return
        _fail, _worth, truck_id, person, recovery, index = event
        self.seen.add((truck_id, person, recovery))
        before = None if self.current is None else self.current.result.raw_cost
        if self._try_fly(truck_id, person, recovery, world, speed, deadline):
            self.repairs += 1
            return
        order = self.routes[truck_id]
        dest = self._latest_slot_before(order, person, event[0], world, speed, meters)
        moved = or_opt(order, index, 1, dest)
        if moved == list(order):
            return
        old = list(order)
        self.routes[truck_id] = moved
        self._try_fly(truck_id, person, recovery, world, speed, deadline)
        after = None if self.current is None else self.current.result.raw_cost
        if before is None or (after is not None and after < before - 1e-9):
            self.repairs += 1
            self.seen.clear()
            return
        self.routes[truck_id] = old

    def _next_event(self, world, speed, meters):
        best = None
        params = world.params
        for truck_id, order in enumerate(self.routes):
            clocks = _clocks(order, world, speed, meters)
            for index, person in enumerate(order):
                if world.mass(person) > params.drone_kg + 1e-9 or person in self.held:
                    continue
                earlier = order[:index]
                launch_after = 0 if not earlier else earlier[-1]
                depart = 0.0 if launch_after == 0 else clocks.get(launch_after, 0.0)
                for recovery in order[index + 1:]:
                    if (truck_id, person, recovery) in self.seen:
                        continue
                    gap = _gap_meters(order, launch_after, recovery, meters)
                    drone_m = _straight(world, launch_after, person) + _straight(world, person, recovery)
                    if drone_m > range_m(world.mass(person), params):
                        continue
                    fail = certificate_failure(depart, gap, drone_m, speed, params, 1)
                    if fail is None:
                        if not igp_rendezvous_holds(gap, drone_m, depart, speed, params, 1):
                            continue
                        fail = params.horizon_s
                    elif fail <= depart + 1e-6:
                        continue
                    nxt = order[index + 1]
                    detour = (
                        _road(meters, launch_after, person)
                        + _road(meters, person, nxt)
                        - _road(meters, launch_after, nxt)
                    )
                    worth = open_contract_value(detour, gap, drone_m, depart, speed, params, world.mass(person))
                    if worth is None or worth <= 0.0:
                        continue
                    cand = (fail, -worth, truck_id, person, recovery, index)
                    if best is None or cand < best:
                        best = cand
        return best

    def _latest_slot_before(self, order, person, fail_at, world, speed, meters) -> int:
        rest = [cid for cid in order if cid != person]
        t_s = 0.0
        prev = 0
        times = []
        for cid in rest:
            dist = _road(meters, prev, cid)
            if dist < float("inf"):
                t_s += truck_seconds(dist, t_s, speed)
            t_s += world.params.ground_s
            times.append(t_s)
            prev = cid
        dest = 0
        for slot, _cid in enumerate(rest):
            pred_t = 0.0 if slot == 0 else times[slot - 1]
            if pred_t < fail_at:
                dest = slot
        if times and times[-1] < fail_at:
            dest = len(rest)
        return dest

    def _try_fly(self, truck_id, person, recovery, world, speed, deadline) -> bool:
        if person not in self.routes[truck_id] or recovery not in self.routes[truck_id]:
            return False
        if self.routes[truck_id].index(person) >= self.routes[truck_id].index(recovery):
            return False
        before = None if self.current is None else self.current.result.raw_cost
        for slot in range(world.params.drones_per_truck):
            trial = dict(self.held)
            trial[person] = (truck_id, recovery, slot)
            plan = self._plan_from(self.routes, trial, world, speed, deadline)
            if not self._note(plan, world, speed, deadline):
                continue
            after = self.current.result.raw_cost
            if before is not None and after >= before - 1e-9:
                continue
            self._accept(plan, world)
            return True
        return False

    def _slide(self, world):
        for order in self.routes:
            light = [cid for cid in order if world.mass(cid) <= world.params.drone_kg + 1e-9]
            if len(order) < 2 or not light:
                continue
            index = order.index(light[self.rng.randrange(len(light))])
            dest = self.rng.randrange(len(order) - 1)
            moved = or_opt(order, index, 1, dest)
            order[:] = moved
            return

    def _plan_from(self, routes, held, world, speed, deadline):
        working = [list(order) for order in routes]
        while len(working) < world.n_trucks:
            working.append([])
        present = {cid for order in routes for cid in order}
        for person, (truck_id, recovery, _slot) in held.items():
            order = working[truck_id]
            if person in present or person in order:
                continue
            if recovery in order:
                order.insert(order.index(recovery), person)
            else:
                order.append(person)
        trucks = [
            TruckRoute(i, [Stop(cid, True) for cid in order], [])
            for i, order in enumerate(working[: world.n_trucks])
        ]
        plan = Plan(self.method, world.instance_name, world.seed, trucks)
        for person, obj in held.items():
            drafted = self._peel_person(plan, person, obj, world, speed, deadline)
            if drafted is not None:
                plan = drafted
        return plan

    def _peel_person(self, plan, person, obj, world, speed, deadline):
        truck_id, recovery, slot = obj
        truck = next((item for item in plan.trucks if item.truck_id == truck_id), None)
        if truck is None:
            return None
        ids = [stop.customer_id for stop in truck.stops]
        if person not in ids or recovery not in ids:
            return None
        index = ids.index(person)
        rec = ids.index(recovery)
        if rec <= index:
            return None
        return _peel_at(
            plan, truck, index, world, speed, deadline,
            recovery_index=rec, slot=slot, rng=self.rng,
        )

    def _accept(self, plan, world):
        routes = []
        seen = set()
        held = {}
        for truck in plan.trucks:
            order = []
            for stop in truck.stops:
                if stop.ground and stop.customer_id not in seen:
                    order.append(stop.customer_id)
                    seen.add(stop.customer_id)
            for sortie in truck.sorties:
                if not sortie.customers:
                    continue
                flyer = sortie.customers[0]
                seen.add(flyer)
                if 0 <= sortie.recovery_index < len(truck.stops):
                    recovery = truck.stops[sortie.recovery_index].customer_id
                    held[flyer] = (truck.truck_id, recovery, sortie.drone_slot)
            routes.append(order)
        while len(routes) < world.n_trucks:
            routes.append([])
        for cid in world.customers:
            if cid not in seen:
                routes[0].append(cid)
                held.pop(cid, None)
        self.routes = routes
        self.held = held
