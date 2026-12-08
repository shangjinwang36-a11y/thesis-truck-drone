"""CAF：时钟拍卖融合。已被撤下，不再是本文方法。

车机协同配送里的拍卖已经发表过，见模糊拍卖遗传算法。
"""

拍卖算法是 Bertsekas 1979 年给指派问题写的：每个人对物品出价，
物品价格被抬高，直到指派满足 ε-互补松弛。IGP 是 Ichoua、Gendreau、Potvin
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
from .construct import _peel_at, build_plan
from .deadline import DeadlineExceeded, check_deadline
from .hgs import _deadline_stub, _empty_plan, _evaluate
from .plan import Plan, Stop, TruckRoute
from .rendezvous import igp_rendezvous_holds, open_contract_value, truck_seconds
from .search_budget import SearchRecord, Stage, spend_search_budget
from .shared_search import rebind_plan, road_meters
from .speeds import SpeedModel

# Bertsekas 拍卖的最小加价。不是对着某次实验格子调的。
EPSILON = 0.01


def bid_once(person, objects, value_of, prices, assignment, epsilon: float = EPSILON):
    """一个人出价。现价已经不低于价值时，人留在卡车上，不抬价。"""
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
    if best_profit <= 0.0:
        assignment[person] = None
        return prices, assignment, False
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


class ClockAuction:
    def __init__(self, world, seed, start=None, method_name=None):
        self.world = world
        self.start = start
        self.method = method_name or "CAF"
        self.rng = Random(seed)
        self.record = SearchRecord()
        self.current = None
        self.prices = {}
        self.routes = []
        self.held = {}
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
                self._initial_routes(world, speed, stage.main_end)
                meters = road_meters(world, stage.main_end)
                self._note(self._plan_from(self.routes, {}, world, speed, stage.main_end), world, speed, stage.main_end)
                while perf_counter() < stage.main_end:
                    check_deadline(stage.main_end)
                    self._auction(world, speed, meters, stage.main_end)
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
            return False
        ind = _evaluate(plan, world, speed, self.method, deadline)
        self.joint_calls += 1
        if ind.result.feasible and (self.current is None or ind.result.raw_cost < self.current.result.raw_cost):
            self.current = ind
            return True
        return False

    def _worth_table(self, world, speed, meters):
        table = {}
        meta = {}
        for truck_id, order in enumerate(self.routes):
            clocks = _clocks(order, world, speed, meters)
            meta[truck_id] = (order, clocks)
            for rec_at, recovery in enumerate(order):
                if rec_at == 0:
                    continue
                for slot in range(world.params.drones_per_truck):
                    obj = (truck_id, recovery, slot)
                    for person in order[:rec_at]:
                        if world.mass(person) > world.params.drone_kg + 1e-9:
                            table[(person, obj)] = None
                            continue
                        earlier = [cid for cid in order[: order.index(person)] ]
                        launch_after = 0 if not earlier else earlier[-1]
                        nxt = order[order.index(person) + 1]
                        prev = launch_after
                        detour = (
                            _road(meters, prev, person)
                            + _road(meters, person, nxt)
                            - _road(meters, prev, nxt)
                        )
                        gap = _gap_meters(order, launch_after, recovery, meters)
                        drone_m = _straight(world, launch_after, person) + _straight(world, person, recovery)
                        when = clocks.get(launch_after, 0.0)
                        if not igp_rendezvous_holds(gap, drone_m, when, speed, world.params, 1):
                            table[(person, obj)] = None
                            continue
                        worth = open_contract_value(
                            detour, gap, drone_m, when, speed, world.params, world.mass(person),
                        )
                        table[(person, obj)] = None if worth is None or worth <= 0.0 else worth
        return table, meta

    def _auction(self, world, speed, meters, deadline):
        self._release_expired(world, speed, meters)
        table, _meta = self._worth_table(world, speed, meters)
        objects = list({obj for (_person, obj) in table})
        persons = [
            cid
            for order in self.routes
            for cid in order
            if world.mass(cid) <= world.params.drone_kg + 1e-9 and cid not in self.held
        ]

        def value_of(person, obj):
            return table.get((person, obj))

        assignment = {}
        bids = 0
        limit = max(1, len(persons) * 4)
        while bids < limit:
            pending = [cid for cid in persons if cid not in assignment]
            if not pending:
                break
            person = max(pending, key=lambda cid: self._best_profit(cid, objects, value_of))
            self.prices, assignment, _placed = bid_once(person, objects, value_of, self.prices, assignment)
            bids += 1
        proposed = {person: obj for person, obj in assignment.items() if obj is not None}
        flying = {person for person in proposed}
        proposed = {person: obj for person, obj in proposed.items() if obj[1] not in flying}
        ranked = sorted(
            proposed.items(),
            key=lambda item: (value_of(item[0], item[1]) or 0.0) - self.prices.get(item[1], 0.0),
            reverse=True,
        )
        self.rounds += 1
        self.loser = None
        kept = False
        for person, obj in ranked:
            if person not in self._flat() or obj[1] not in self._flat():
                continue
            trial = dict(self.held)
            trial[person] = obj
            plan = self._plan_from(self.routes, trial, world, speed, deadline)
            before = None if self.current is None else self.current.result.raw_cost
            if not self._note(plan, world, speed, deadline):
                worth = value_of(person, obj) or 0.0
                self.prices[obj] = max(self.prices.get(obj, 0.0), worth)
                if self.loser is None or worth > self.loser[0]:
                    self.loser = (worth, person, obj[1], obj[0])
                continue
            after = self.current.result.raw_cost
            if before is not None and after >= before - 1e-9:
                continue
            self._accept(plan, world)
            kept = True
        self.awards = len(self.held)
        if not kept:
            self._nudge(world)

    def _best_profit(self, person, objects, value_of):
        best = 0.0
        for obj in objects:
            worth = value_of(person, obj)
            if worth is None:
                continue
            best = max(best, worth - self.prices.get(obj, 0.0))
        return best

    def _release_expired(self, world, speed, meters):
        """飞走之后时钟变了。席位不再满足 IGP 时，客户回到这辆卡车，价格不删。"""
        for person, obj in list(self.held.items()):
            truck_id, recovery, _slot = obj
            order = list(self.routes[truck_id])
            if recovery not in order:
                self._insert(person, obj)
                del self.held[person]
                continue
            if person not in order:
                order.insert(order.index(recovery), person)
            clocks = _clocks(order, world, speed, meters)
            if self._one_worth(person, obj, order, clocks, world, speed, meters) is None:
                self._insert(person, obj)
                del self.held[person]

    def _one_worth(self, person, obj, order, clocks, world, speed, meters):
        _truck_id, recovery, _slot = obj
        if person not in order or recovery not in order or order.index(person) >= order.index(recovery):
            return None
        if world.mass(person) > world.params.drone_kg + 1e-9:
            return None
        earlier = [cid for cid in order[: order.index(person)]]
        launch_after = 0 if not earlier else earlier[-1]
        nxt = order[order.index(person) + 1]
        detour = (
            _road(meters, launch_after, person)
            + _road(meters, person, nxt)
            - _road(meters, launch_after, nxt)
        )
        gap = _gap_meters(order, launch_after, recovery, meters)
        drone_m = _straight(world, launch_after, person) + _straight(world, person, recovery)
        when = clocks.get(launch_after, 0.0)
        if not igp_rendezvous_holds(gap, drone_m, when, speed, world.params, 1):
            return None
        worth = open_contract_value(detour, gap, drone_m, when, speed, world.params, world.mass(person))
        if worth is None or worth <= 0.0:
            return None
        return worth

    def _flat(self):
        return {cid for order in self.routes for cid in order}

    def _insert(self, person, obj):
        truck_id, recovery, _slot = obj
        order = self.routes[truck_id]
        if person in order:
            return
        if recovery in order:
            order.insert(order.index(recovery), person)
        else:
            order.append(person)

    def _nudge(self, world):
        """没成交的最高出价者沿本车向他要的接机点挪一位，席位按新时钟重开。"""
        loser = getattr(self, "loser", None)
        if loser is not None:
            _worth, person, recovery, truck_id = loser
            order = self.routes[truck_id]
            if person in order and recovery in order:
                i = order.index(person)
                j = order.index(recovery)
                if i + 1 < j:
                    order[i], order[i + 1] = order[i + 1], order[i]
                    return
                if i > 0:
                    order[i], order[i - 1] = order[i - 1], order[i]
                    return
        for order in self.routes:
            light = [cid for cid in order if world.mass(cid) <= world.params.drone_kg + 1e-9]
            if len(order) < 2 or not light:
                continue
            index = order.index(light[self.rng.randrange(len(light))])
            other = index + 1 if index + 1 < len(order) else index - 1
            order[index], order[other] = order[other], order[index]
            return

    def _plan_from(self, routes, held, world, speed, deadline):
        working = [list(order) for order in routes]
        while len(working) < world.n_trucks:
            working.append([])
        for person, (truck_id, recovery, _slot) in held.items():
            order = working[truck_id]
            if person in self._flat() or person in order:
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
                person = sortie.customers[0]
                seen.add(person)
                if 0 <= sortie.recovery_index < len(truck.stops):
                    recovery = truck.stops[sortie.recovery_index].customer_id
                    held[person] = (truck.truck_id, recovery, sortie.drone_slot)
            routes.append(order)
        while len(routes) < world.n_trucks:
            routes.append([])
        for cid in world.customers:
            if cid not in seen:
                routes[0].append(cid)
                held.pop(cid, None)
        self.routes = routes
        self.held = held
