"""CAF：时钟拍卖融合。本文的离线方法。

拍卖算法是 Bertsekas 1979 年给指派问题写的：每个人对物品出价，
物品价格被抬高，直到指派满足 ε-互补松弛。IGP 是 Ichoua、Gendreau、Prins
2003 年的分段常速行程，用来算卡车从某一时刻出发要开多久。

这两件事分开都有人做过。遗传加大邻域、遗传加动态规划、模拟退火加变邻域，
在车辆路径或卡车–无人机上也都有人融合过。

这里的融合是：拍卖的商品不是固定的任务，而是本车接机席位。
一个席位只有在「无人机直线飞完的时间 ≤ 卡车按当前时钟用 IGP 开到该停靠点的时间
加站内等待」时才存在。客户只许买自己这辆车上、排在自己后面的席位，不跨车，
一趟不超过 4 kg。出价是省下的里程费和工时费减去电费，再减去该席位的现价。
成交后，飞走的客户离开卡车，后面的 IGP 时钟变了，有的席位消失，有的席位出现，
拍卖用旧价格继续。价格和时钟互相改，直到这一轮的指派不再变。

没有 IGP，席位集合是死的，那就只是普通拍卖。没有拍卖，只是按时间检查挑一条航次。
"""
from __future__ import annotations

from random import Random
from time import perf_counter

from .aerial_insert import improve_air_insertions
from .construct import _bind_sortie_path, build_plan
from .deadline import DeadlineExceeded, check_deadline
from .hgs import _deadline_stub, _empty_plan, _evaluate
from .plan import Plan, Sortie, Stop, TruckRoute
from .rendezvous import igp_rendezvous_holds, open_contract_value, truck_seconds
from .search_budget import SearchRecord, Stage, spend_search_budget
from .shared_search import rebind_plan, road_meters
from .speeds import SpeedModel

# Bertsekas 拍卖的最小加价。不是对着某次实验格子调的。
EPSILON = 0.01


def bid_once(person, objects, value_of, prices, assignment, epsilon: float = EPSILON):
    """一个人出价。返回新价格、新指派，以及这一手有没有把人派到席位上。"""
    profits = []
    for obj in objects:
        worth = value_of(person, obj)
        if worth is None:
            continue
        profits.append((worth - prices.get(obj, 0.0), obj))
    prices = dict(prices)
    assignment = dict(assignment)
    if not profits:
        assignment[person] = None
        return prices, assignment, False
    profits.sort(reverse=True)
    best_profit, best_obj = profits[0]
    second_profit = profits[1][0] if len(profits) > 1 else best_profit - epsilon
    prices[best_obj] = prices.get(best_obj, 0.0) + (best_profit - second_profit + epsilon)
    for other, owned in list(assignment.items()):
        if owned == best_obj:
            del assignment[other]
    assignment[person] = best_obj
    return prices, assignment, True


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


class ClockAuction:
    def __init__(self, world, seed, start=None, method_name=None):
        self.world = world
        self.start = start
        self.method = method_name or "CAF"
        self.rng = Random(seed)
        self.record = SearchRecord()
        self.current = None
        self.prices = {}
        self.rounds = 0
        self.awards = 0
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
                routes = self._initial_routes(world, speed, stage.main_end)
                meters = road_meters(world, stage.main_end)
                while perf_counter() < stage.main_end:
                    check_deadline(stage.main_end)
                    routes, changed = self._auction(routes, world, speed, meters, stage.main_end)
                    self.rounds += 1
                    if not changed:
                        routes = self._nudge(routes, world)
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
        self.current = _evaluate(prepared, world, speed, self.method, deadline)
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
        return routes[: world.n_trucks]

    def _auction(self, routes, world, speed, meters, deadline):
        objects = []
        owners = {}
        for truck_id, order in enumerate(routes):
            clocks = _clocks(order, world, speed, meters)
            for rec_at, recovery in enumerate(order):
                if rec_at == 0:
                    continue
                for slot in range(world.params.drones_per_truck):
                    obj = (truck_id, recovery, slot)
                    objects.append(obj)
                    owners[obj] = (order, rec_at, clocks)
        persons = [
            cid for cid in world.customers
            if world.mass(cid) <= world.params.drone_kg + 1e-9
        ]

        def value_of(person, obj):
            truck_id, recovery, _slot = obj
            order, rec_at, clocks = owners[obj]
            if person not in order or recovery not in order or order.index(person) >= rec_at:
                return None
            earlier = [cid for cid in order[:rec_at] if cid != person]
            launch_after = 0 if not earlier else earlier[-1]
            gap = _road(meters, launch_after, recovery)
            drone_m = _straight(world, launch_after, person) + _straight(world, person, recovery)
            when = clocks.get(launch_after, 0.0)
            if not igp_rendezvous_holds(gap, drone_m, when, speed, world.params, 1):
                return None
            worth = open_contract_value(max(gap, 1.1), gap, drone_m, when, speed, world.params, world.mass(person))
            if worth is None or worth <= 0.0:
                return None
            return worth

        assignment = {}
        changed = False
        for _round in range(max(1, len(persons) * max(1, len(objects)))):
            pending = [cid for cid in persons if cid not in assignment]
            if not pending:
                break
            person = pending[0]
            self.prices, assignment, placed = bid_once(person, objects, value_of, self.prices, assignment)
            changed = changed or placed
        plan = self._materialize(routes, assignment, world, speed, deadline)
        if plan is not None:
            ind = _evaluate(plan, world, speed, self.method, deadline)
            self.joint_calls += 1
            if ind.result.feasible and (self.current is None or ind.result.raw_cost < self.current.result.raw_cost):
                self.current = ind
                self.awards += sum(1 for obj in assignment.values() if obj is not None)
                routes = self._routes_from_plan(ind.plan, world)
                return routes, True
        return routes, False

    def _nudge(self, routes, world):
        """拍卖已经平衡时，把一个仍在车上的轻货在本车序列里后移一位，让席位重开。"""
        for order in routes:
            light = [cid for cid in order if world.mass(cid) <= world.params.drone_kg + 1e-9]
            if len(light) < 2:
                continue
            cid = light[0]
            index = order.index(cid)
            if index + 1 >= len(order):
                continue
            moved = list(order)
            moved[index], moved[index + 1] = moved[index + 1], moved[index]
            order[:] = moved
            return routes
        return routes

    def _materialize(self, routes, assignment, world, speed, deadline):
        flying = {}
        for person, obj in assignment.items():
            if obj is None:
                continue
            truck_id, recovery, slot = obj
            flying.setdefault(truck_id, []).append((person, recovery, slot))
        trucks = []
        covered = []
        for truck_id, order in enumerate(routes):
            taken = {person for person, _recovery, _slot in flying.get(truck_id, [])}
            ground = [cid for cid in order if cid not in taken]
            stops = [Stop(cid, True) for cid in ground]
            sorties = []
            for person, recovery, slot in flying.get(truck_id, []):
                if recovery not in ground:
                    return None
                rec_i = ground.index(recovery)
                bound = _bind_sortie_path(world, stops, rec_i, speed, deadline, mileage_ratio=0.5)
                if bound is None:
                    return None
                arc_id, mileage = bound
                sorties.append(Sortie(slot, [person], rec_i, arc_id, mileage, rec_i, False))
                covered.append(person)
            covered.extend(ground)
            trucks.append(TruckRoute(truck_id, stops, sorties))
        if set(covered) != set(world.customers) or len(covered) != len(set(covered)):
            return None
        return Plan(self.method, world.instance_name, world.seed, trucks)

    def _routes_from_plan(self, plan: Plan, world):
        routes = []
        seen = set()
        for truck in plan.trucks:
            order = [stop.customer_id for stop in truck.stops if stop.customer_id not in seen]
            seen.update(order)
            for sortie in truck.sorties:
                for cid in sortie.customers:
                    if cid not in seen:
                        order.append(cid)
                        seen.add(cid)
            routes.append(order)
        while len(routes) < world.n_trucks:
            routes.append([])
        return routes
