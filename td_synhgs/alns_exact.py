"""XALNS：精确覆盖自适应大邻域。本文的离线方法。

自适应大邻域是 Ropke 与 Pisinger 2006 年的算法：按权重轮盘选择破坏算子，
用模拟退火决定收不收，再按 σ=33、9、13 和反应系数 0.1 更新权重。
精确覆盖是 Knuth 的 Algorithm X：每次选剩余行数最少的列，分支，覆盖，回溯。

自适应大邻域加大规模邻域里的集合划分已经有人做过：把搜索中产生的整条路线放进池子，
偶尔解一次集合划分，重新拼接路线（例如 Dumez、Tilk、Irnich，EURO Journal on
Transportation and Logistics，2021）。遗传加自适应大邻域、Q 学习加自适应大邻域，
在卡车–无人机上也已经有了。那些不是这里的融合。

这里每一次修复都是一次精确覆盖，列是刚被破坏掉的客户，行只有两类：
把客户插回这辆车的某个位置，或者让这名不超过 4 kg 的客户单独飞一趟。
航次行要同时满足：不跨车，以及无人机直线时间不超过卡车按当前出发时刻用 IGP
开到本车后续停靠点的时间加站内等待。
飞走的客户离开卡车之后时钟变了，有的行消失，精确覆盖再解一次。
权重学的是哪一种破坏能留下经得起这次重解的覆盖。

没有精确覆盖，自适应大邻域只能按插入费用把客户塞回去，看不见航次行。
没有自适应大邻域，精确覆盖不知道该拆开哪一组客户，也不更新下一次拆谁。
"""
from __future__ import annotations

from math import exp, log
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

# Ropke、Pisinger，Transportation Science，2006。不随墙钟改变。
SIGMA_BEST = 33.0
SIGMA_BETTER = 9.0
SIGMA_ACCEPT = 13.0
REACTION = 0.1
COOLING = 0.999
# 精确覆盖的列数上限。再大时 Algorithm X 的分支不再适合放进每一次修复。
COVER_LIMIT = 4


def algorithm_x(rows, node_limit: int = 5000):
    """最小费用精确覆盖。rows 的每项是 (名字, 覆盖的列, 费用)。

    没有行能盖住某一列时返回 None。节点上限内没找到完整覆盖也返回 None。
    """
    by_col = {}
    universe = set()
    usable = []
    for key, cols, cost in rows:
        cols = frozenset(cols)
        if not cols:
            continue
        usable.append((key, cols, cost))
        universe |= cols
        for col in cols:
            by_col.setdefault(col, []).append((key, cols, cost))
    if not universe or any(col not in by_col for col in universe):
        return None
    best = [None]
    nodes = [0]

    def search(remain, chosen, cost):
        nodes[0] += 1
        if nodes[0] > node_limit:
            return
        if best[0] is not None and cost >= best[0][1] - 1e-12:
            return
        if not remain:
            best[0] = (list(chosen), cost)
            return
        col = min(remain, key=lambda item: len(by_col[item]))
        options = [item for item in by_col[col] if item[1] <= remain]
        options.sort(key=lambda item: item[2])
        for key, cols, row_cost in options:
            search(remain - cols, chosen + [key], cost + row_cost)
            if nodes[0] > node_limit:
                return

    search(set(universe), [], 0.0)
    return best[0]


def fits_drone_slots(intervals, slots: int) -> bool:
    """同一辆车上重叠的航次不得超过无人机架数。同一时刻先回收、再放飞。"""
    events = []
    for start, end in intervals:
        if end < start:
            return False
        events.append((start, 1))
        events.append((end, -1))
    events.sort(key=lambda item: (item[0], item[1]))
    active = 0
    for _moment, delta in events:
        active += delta
        if active > slots:
            return False
    return True


def assign_slots(intervals, slots: int):
    """按起飞时刻把航次分到无人机上。返回 person -> slot，放不下时返回 None。"""
    free_at = [-1.0] * slots
    assigned = {}
    order = sorted(range(len(intervals)), key=lambda index: intervals[index][0])
    for index in order:
        start, end, person = intervals[index]
        placed = None
        for slot in range(slots):
            if free_at[slot] <= start + 1e-9:
                free_at[slot] = end
                placed = slot
                break
        if placed is None:
            return None
        assigned[person] = placed
    return assigned


def accept_annealing(delta: float, temperature: float, draw: float) -> bool:
    """Ropke 与 Pisinger 使用的模拟退火接受。变好一定收；变差按温度收。"""
    if delta <= 0.0:
        return True
    if temperature <= 1e-12:
        return False
    return draw < exp(-delta / temperature)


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


class ExactCoverAlns:
    def __init__(self, world, seed, start=None, method_name=None):
        self.world = world
        self.start = start
        self.method = method_name or "XALNS"
        self.rng = Random(seed)
        self.record = SearchRecord()
        self.current = None
        self.routes = []
        self.held = {}
        self.weights = [1.0, 1.0, 1.0]
        self.iterations = 0
        self.covers = 0
        self.keep_sorties = True
        self.distance = "road"
        self.use_joint = True
        self.use_restart = True
        self.use_rendezvous = True
        self.refine_departures = True
        self.joint_calls = 0
        self.shared_restarts = 0
        self.temperature = 1.0
        self.anchor_cost = None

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
                seeded = self._note(
                    self._plan_from(self.routes, {}, world, speed, stage.main_end),
                    world, speed, stage.main_end,
                )
                anchor = seeded.raw_cost if seeded is not None and seeded.feasible else 1.0
                self.anchor_cost = anchor
                self.temperature = max(1e-6, abs(anchor) * 0.05 / log(2.0))
                while perf_counter() < stage.main_end:
                    check_deadline(stage.main_end)
                    self._step(world, speed, meters, stage.main_end)
                    self.temperature *= COOLING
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

    def _note(self, plan, world, speed, deadline):
        if plan is None:
            return None
        ind = _evaluate(plan, world, speed, self.method, deadline)
        self.joint_calls += 1
        if ind.result.feasible and (self.current is None or ind.result.raw_cost < self.current.result.raw_cost - 1e-9):
            self.current = ind
        return ind.result

    def _step(self, world, speed, meters, deadline):
        self.iterations += 1
        operator = self._roulette()
        routes = [list(order) for order in self.routes]
        held = dict(self.held)
        removed = self._destroy(routes, held, operator, world, meters)
        if not removed:
            return
        self._cover_removed(routes, held, removed, world, speed, meters)
        before = None if self.current is None else self.current.result.raw_cost
        plan = self._plan_from(routes, held, world, speed, deadline)
        result = self._note(plan, world, speed, deadline)
        if result is None or not result.feasible or self.anchor_cost is None:
            self._learn(operator, 0.0)
            return
        delta = result.raw_cost - self.anchor_cost
        new_best = before is None or result.raw_cost < before - 1e-9
        if not accept_annealing(delta, self.temperature, self.rng.random()):
            self._learn(operator, 0.0)
            return
        self.routes, self.held = routes, held
        self.anchor_cost = result.raw_cost
        self.covers += 1
        if new_best:
            self._learn(operator, SIGMA_BEST)
        elif delta < -1e-9:
            self._learn(operator, SIGMA_BETTER)
        else:
            self._learn(operator, SIGMA_ACCEPT)

    def _roulette(self) -> int:
        total = sum(self.weights)
        draw = self.rng.random() * total
        cursor = 0.0
        for index, weight in enumerate(self.weights):
            cursor += weight
            if draw <= cursor:
                return index
        return len(self.weights) - 1

    def _learn(self, operator: int, score: float):
        self.weights[operator] = max(
            0.05,
            (1.0 - REACTION) * self.weights[operator] + REACTION * score,
        )

    def _destroy(self, routes, held, operator: int, world, meters):
        pool = [(truck_id, cid) for truck_id, order in enumerate(routes) for cid in order]
        pool.extend((truck_id, person) for person, (truck_id, _recovery, _slot) in held.items())
        if not pool:
            return []
        count = min(COVER_LIMIT, len(pool))
        if operator == 0:
            self.rng.shuffle(pool)
            chosen = pool[:count]
        elif operator == 1:
            scored = []
            for truck_id, cid in pool:
                order = routes[truck_id]
                if cid not in order:
                    scored.append((0.0, truck_id, cid))
                    continue
                index = order.index(cid)
                prev = 0 if index == 0 else order[index - 1]
                nxt = order[index + 1] if index + 1 < len(order) else None
                if nxt is None:
                    detour = _road(meters, prev, cid)
                else:
                    detour = _road(meters, prev, cid) + _road(meters, cid, nxt) - _road(meters, prev, nxt)
                scored.append((detour if detour < float("inf") else 0.0, truck_id, cid))
            scored.sort(reverse=True)
            chosen = [(truck_id, cid) for _detour, truck_id, cid in scored[:count]]
        else:
            seed = pool[self.rng.randrange(len(pool))][1]
            chosen = []
            rest = list(pool)
            while rest and len(chosen) < count:
                rest.sort(key=lambda item: _straight(world, seed, item[1]))
                window = rest[: max(1, min(3, len(rest)))]
                pick = window[self.rng.randrange(len(window))]
                chosen.append(pick)
                rest = [item for item in rest if item[1] != pick[1]]
                seed = pick[1]
        removed = []
        for truck_id, cid in chosen:
            if cid in routes[truck_id]:
                routes[truck_id].remove(cid)
                removed.append((cid, truck_id))
            elif cid in held and held[cid][0] == truck_id:
                del held[cid]
                removed.append((cid, truck_id))
        return removed

    def _cover_removed(self, routes, held, removed, world, speed, meters):
        by_truck = {}
        for person, truck_id in removed:
            by_truck.setdefault(truck_id, []).append(person)
        for truck_id, people in by_truck.items():
            self._cover_truck(routes, held, truck_id, people, world, speed, meters)
            stale = []
            for person in people:
                if person not in held:
                    continue
                if not self._held_holds(routes, person, held[person], world, speed, meters):
                    stale.append(person)
            if not stale:
                continue
            for person in stale:
                del held[person]
            self._cover_truck(routes, held, truck_id, stale, world, speed, meters)

    def _cover_truck(self, routes, held, truck_id, people, world, speed, meters):
        rows, detail = self._rows(routes[truck_id], truck_id, people, world, speed, meters)
        for _attempt in range(COVER_LIMIT):
            found = algorithm_x(rows)
            if found is None:
                for person in people:
                    if person not in routes[truck_id] and person not in held:
                        routes[truck_id].append(person)
                return
            keys, _cost = found
            ground_jobs = []
            flown = []
            for key in keys:
                kind, payload = detail[key]
                if kind == "ground":
                    ground_jobs.append(payload)
                else:
                    bundle, recovery, start, end = payload
                    if isinstance(bundle, int):
                        bundle = (bundle,)
                    for person in bundle:
                        flown.append((person, recovery, start, end))
            intervals = [(start, end, person, recovery) for person, recovery, start, end in flown]
            assigned = assign_slots(
                [(start, end, person) for start, end, person, _recovery in intervals],
                world.params.drones_per_truck,
            )
            if assigned is not None:
                for person, index in sorted(ground_jobs, key=lambda item: item[1], reverse=True):
                    index = max(0, min(index, len(routes[truck_id])))
                    if person not in routes[truck_id]:
                        routes[truck_id].insert(index, person)
                for _start, _end, person, recovery in intervals:
                    held[person] = (truck_id, recovery, assigned[person])
                    if person in routes[truck_id]:
                        routes[truck_id].remove(person)
                return
            fly_keys = [key for key in keys if detail[key][0] == "fly"]
            if not fly_keys:
                break
            banned = fly_keys[0]
            rows = [row for row in rows if row[0] != banned]
        for person in people:
            if person not in routes[truck_id] and person not in held:
                routes[truck_id].append(person)

    def _rows(self, order, truck_id, people, world, speed, meters):
        params = world.params
        clocks = _clocks(order, world, speed, meters)
        rows = []
        detail = {}
        serial = 0

        def add(kind, cols, cost, payload):
            nonlocal serial
            key = serial
            serial += 1
            rows.append((key, frozenset(cols), cost))
            detail[key] = (kind, payload)

        light = [cid for cid in people if world.mass(cid) <= params.drone_kg + 1e-9]
        for person in people:
            departs = [0.0]
            prev = 0
            t_s = 0.0
            for cid in order:
                dist = _road(meters, prev, cid)
                if dist < float("inf"):
                    t_s += truck_seconds(dist, t_s, speed)
                departs.append(t_s)
                t_s += params.ground_s
                prev = cid
            for index in range(len(order) + 1):
                prev_id = 0 if index == 0 else order[index - 1]
                nxt_id = order[index] if index < len(order) else None
                if nxt_id is None:
                    detour = _road(meters, prev_id, person)
                else:
                    detour = (
                        _road(meters, prev_id, person)
                        + _road(meters, person, nxt_id)
                        - _road(meters, prev_id, nxt_id)
                    )
                if detour >= float("inf"):
                    detour = 0.0
                km = max(detour, 0.0) / 1000.0
                drive_s = truck_seconds(max(detour, 0.0), departs[index], speed)
                cost = (params.cost_truck_per_km + params.cost_fuel_per_km) * km
                cost += params.cost_labor_per_hour * drive_s / 3600.0
                add("ground", [person], cost, (person, index))
        for recovery_at, recovery in enumerate(order):
            launch_after = 0 if recovery_at == 0 else order[recovery_at - 1]
            depart = 0.0 if launch_after == 0 else clocks.get(launch_after, 0.0)
            gap = _gap_meters(order, launch_after, recovery, meters)
            for person in light:
                drone_m = _straight(world, launch_after, person) + _straight(world, person, recovery)
                if drone_m > range_m(world.mass(person), params):
                    continue
                if not igp_rendezvous_holds(gap, drone_m, depart, speed, params, 1):
                    continue
                worth = open_contract_value(max(gap, 1.1), gap, drone_m, depart, speed, params, world.mass(person))
                if worth is None or worth <= 0.0:
                    continue
                end = depart + drone_m / params.drone_mps + params.drone_delivery_s
                add("fly", [person], -worth, (person, recovery, depart, end))
        rows = [row for row in rows if row[1]]
        return rows, detail

    def _held_holds(self, routes, person, obj, world, speed, meters):
        truck_id, recovery, _slot = obj
        order = routes[truck_id]
        if recovery not in order:
            return False
        launch_after = 0
        rec_at = order.index(recovery)
        if rec_at > 0:
            launch_after = order[rec_at - 1]
        clocks = _clocks(order, world, speed, meters)
        depart = 0.0 if launch_after == 0 else clocks.get(launch_after, 0.0)
        gap = _gap_meters(order, launch_after, recovery, meters)
        drone_m = _straight(world, launch_after, person) + _straight(world, person, recovery)
        return igp_rendezvous_holds(gap, drone_m, depart, speed, world.params, 1)

    def _plan_from(self, routes, held, world, speed, deadline):
        working = [list(order) for order in routes]
        while len(working) < world.n_trucks:
            working.append([])
        present = {cid for order in routes for cid in order}
        for person, (truck_id, recovery, _slot) in list(held.items()):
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
