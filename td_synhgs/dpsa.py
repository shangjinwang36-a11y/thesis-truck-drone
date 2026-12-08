"""DPSA：动态规划与模拟退火的融合。本文的离线方法。

两套算法各自都有人做过。Bouman 等人在 Networks（2018）用动态规划解一车一机、
一趟一客、只在节点起降的旅行商。Kirkpatrick 等人的模拟退火，以及后来单独用于
飞伴旅行商的退火，也都不新。南佛罗里达大学的一篇博士论文把遗传算法和动态规划
接在一起：遗传给出卡车上谁、无人机上谁，动态规划再决定起降点。

这里融合的是另外一对，而且焊死在同一步里。

- 动态规划看一条已经排好的卡车序列。它决定哪些客户留在车上，哪些不超过 4 kg 的客户
  合成一趟，从本车弧上放飞，在这辆车后面的某个客户点接回。合不合法由 IGP 决定：
  无人机的直线飞行时间不得超过卡车按出发时段开过这段路的时间加站内等待。
  慢时段同一段路更久，这趟才飞得成。动态规划同时还给出后悔值：哪个留在车上的轻货，
  本来有一趟更便宜的飞法。
- 模拟退火不自己挑邻域。它只挪动动态规划指出的那个后悔客户，把挪完的新序列交回
  动态规划。费用差用 Metropolis 准则决定收不收，温度按几何冷却。

没有动态规划，退火不知道动谁。没有退火，动态规划只能解一条固定序列。
种群遗传、大邻域权重、变邻域列表都不在这个循环里。
"""
from __future__ import annotations

from math import exp, inf
from random import Random
from time import perf_counter

from .aerial_insert import improve_air_insertions
from .construct import _bind_sortie_path, build_plan
from .deadline import DeadlineExceeded, check_deadline
from .hgs import _deadline_stub, _empty_plan, _evaluate, _rank_key
from .permutation import Decoder
from .plan import Plan, Sortie, Stop, TruckRoute
from .rendezvous import igp_rendezvous_holds, truck_seconds
from .search_budget import SearchRecord, Stage, spend_search_budget
from .shared_search import rebind_plan, road_meters
from .speeds import SpeedModel


def accept_metropolis(delta: float, temperature: float, draw: float) -> bool:
    """Metropolis 准则。变好一定收；变差只按温度收。"""
    if delta <= 0.0:
        return True
    if temperature <= 1e-12:
        return False
    return draw < exp(-delta / temperature)


def _road(table, left: int, right: int) -> float:
    return table.get(left, {}).get(right, inf)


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


def _leg(left, right, bundle, depart, world, speed, meters):
    params = world.params
    gap = _road(meters, left, right)
    if gap == inf:
        return None
    travel = truck_seconds(gap, depart, speed)
    drone_m = 0.0
    if bundle:
        if len(bundle) > 2:
            return None
        mass = sum(world.mass(cid) for cid in bundle)
        if mass > params.drone_kg + 1e-9:
            return None
        cursor = left
        for cid in bundle:
            drone_m += _straight(world, cursor, cid)
            cursor = cid
        drone_m += _straight(world, cursor, right)
        from .physics import range_m
        if drone_m > range_m(mass / len(bundle), params):
            return None
        if not igp_rendezvous_holds(gap, drone_m, depart, speed, params, len(bundle)):
            return None
        fly_s = drone_m / params.drone_mps + len(bundle) * params.drone_delivery_s
        elapsed = max(travel, fly_s) + params.ground_s + params.recovery_s
    else:
        elapsed = travel + params.ground_s
        fly_s = 0.0
    km = gap / 1000.0
    money = (params.cost_truck_per_km + params.cost_fuel_per_km) * km
    money += params.cost_labor_per_hour * elapsed / 3600.0
    if bundle:
        from .physics import cruise_kwh
        energy = cruise_kwh(drone_m, sum(world.mass(cid) for cid in bundle) / len(bundle), params)
        money += params.cost_elec_per_kwh * energy / params.charge_efficiency
    return money, depart + elapsed, fly_s


def pack_route(route, world, speed, meters, depart0: float = 0.0):
    """一条卡车上的动态规划。返回地面序列、飞回某点的客户组、费用、最后后悔的客户。"""
    customers = tuple(route)
    n = len(customers)
    if n == 0:
        return [], [], 0.0, None, 0.0
    cost = [inf] * n
    clock = [depart0] * n
    prev = [-2] * n
    for i in range(n):
        leg = _leg(0, customers[i], customers[:i], depart0, world, speed, meters)
        if leg is not None and leg[0] < cost[i]:
            cost[i], clock[i], prev[i] = leg[0], leg[1], -1
    for j in range(n):
        if cost[j] == inf:
            continue
        for i in range(j + 1, n):
            leg = _leg(customers[j], customers[i], customers[j + 1:i], clock[j], world, speed, meters)
            if leg is None:
                continue
            total = cost[j] + leg[0]
            if total < cost[i]:
                cost[i], clock[i], prev[i] = total, leg[1], j
    if cost[n - 1] == inf:
        return list(customers), [], inf, None, 0.0
    back = _road(meters, customers[n - 1], 0)
    if back < inf:
        cost[n - 1] += (world.params.cost_truck_per_km + world.params.cost_fuel_per_km) * back / 1000.0
        cost[n - 1] += world.params.cost_labor_per_hour * truck_seconds(back, clock[n - 1], speed) / 3600.0
    ground = []
    flies = []
    i = n - 1
    while i >= 0:
        j = prev[i]
        ground.append(customers[i])
        bundle = customers[:i] if j < 0 else customers[j + 1:i]
        if bundle:
            flies.append((tuple(bundle), customers[i]))
        if j < 0:
            break
        i = j
    ground.reverse()
    flown = {cid for bundle, _rec in flies for cid in bundle}
    regret = None
    regret_value = 0.0
    for cid in ground:
        if world.mass(cid) > world.params.drone_kg + 1e-9:
            continue
        # 后悔值：若把它从地面序列里拿掉，前后两点的直连是否比留在车上更符合慢时段。
        index = customers.index(cid)
        left = 0 if index == 0 else customers[index - 1]
        right = 0 if index + 1 == n else customers[index + 1]
        detour = _road(meters, left, cid) + _road(meters, cid, right) - _road(meters, left, right)
        if detour == inf or detour <= 0.0:
            continue
        when = depart0 if index == 0 else clock[index - 1]
        factor = world.params.period_factor(when)
        value = detour * (1.0 / factor - 1.0) if factor > 0.0 else 0.0
        if cid not in flown and value > regret_value:
            regret, regret_value = cid, value
    return ground, flies, cost[n - 1], regret, regret_value


def relocate(order, customer: int, index: int):
    """把后悔客户挪到另一个位置。这是退火唯一的提议，由动态规划指定对象。"""
    kept = [cid for cid in order if cid != customer]
    index = max(0, min(index, len(kept)))
    kept.insert(index, customer)
    return tuple(kept)


class DpsaFusion:
    def __init__(self, world, seed, start=None, method_name=None):
        self.world = world
        self.start = start
        self.method = method_name or "DPSA"
        self.rng = Random(seed)
        self.record = SearchRecord()
        self.current = None
        self.steps = 0
        self.accepted = 0
        self.keep_sorties = True
        self.distance = "road"
        self.use_joint = True
        self.use_restart = True
        self.use_rendezvous = True
        self.refine_departures = True
        self.joint_calls = 0
        self.shared_restarts = 0
        self.decoder = None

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
                order, temperature, incumbent = self._ensure(world, speed, stage.main_end)
                meters = road_meters(world, stage.main_end)
                while perf_counter() < stage.main_end and order is not None:
                    check_deadline(stage.main_end)
                    regret = self._regret(order, world, speed, meters)
                    if regret is None:
                        regret = order[self.rng.randrange(len(order))]
                    placed = relocate(order, regret, self.rng.randrange(len(order)))
                    ind, _cost = self._realize(placed, world, speed, meters, stage.main_end)
                    self.steps += 1
                    self.joint_calls += 1
                    if ind is None or not ind.result.feasible:
                        temperature *= 0.995
                        continue
                    delta = ind.result.raw_cost - incumbent
                    if accept_metropolis(delta, temperature, self.rng.random()):
                        order = placed
                        incumbent = ind.result.raw_cost
                        self.current = ind
                        self.accepted += 1
                    temperature *= 0.995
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
        if self.current is not None:
            return self.current, interrupted
        return _deadline_stub(_empty_plan(world, self.method), self.method), interrupted

    def _ensure(self, world, speed, deadline):
        if self.start is not None:
            prepared = rebind_plan(self.start, world, speed, deadline)
        else:
            prepared = build_plan(world, self.method, self.rng, peel=False, deadline=deadline)
        anchor = _evaluate(prepared, world, speed, self.method, deadline)
        self.decoder = Decoder(world, anchor, speed, False, "road")
        order = tuple(cid for cid in self.decoder.initial)
        if set(order) != set(world.customers):
            order = tuple(world.customers)
        meters = road_meters(world, deadline)
        ind, cost = self._realize(order, world, speed, meters, deadline)
        if ind is None or not ind.result.feasible:
            for seed_order in self.decoder.seeds:
                check_deadline(deadline)
                trial = self.decoder.decode(tuple(seed_order), deadline, max_evals=80)
                if trial.result.feasible:
                    ind = trial
                    order = tuple(seed_order)
                    cost = trial.result.raw_cost
                    break
        if ind is not None and ind.result.feasible:
            self.current = ind
            return order, max(1.0, 0.1 * cost), cost
        self.current = anchor
        base = anchor.result.raw_cost if anchor.result.feasible else 1.0
        return order, max(1.0, 0.1 * base), base

    def _regret(self, order, world, speed, meters):
        routes = self._routes(order, speed, meters)
        best = None
        best_value = 0.0
        for route in routes:
            _ground, _flies, _cost, regret, value = pack_route(route, world, speed, meters)
            if regret is None:
                continue
            if value > best_value:
                best, best_value = regret, value
        return best

    def _routes(self, order, speed, meters):
        if self.decoder is None:
            return [tuple(order)]
        try:
            splits = self.decoder.split(tuple(order), None)
        except Exception:
            return [tuple(order)]
        best = None
        for parts in splits:
            routes = [tuple(route) for route in parts]
            if sum(len(route) for route in routes) != len(order):
                continue
            penalty = 0.0
            feasible_mass = True
            for route in routes:
                if sum(self.world.mass(cid) for cid in route) > self.world.params.truck_kg + 1e-6:
                    feasible_mass = False
                    break
                penalty += pack_route(route, self.world, speed, meters)[2]
            if feasible_mass and (best is None or penalty < best[0]):
                best = (penalty, routes)
        if best is None:
            return [tuple(route) for route in splits[0]] if splits else [tuple(order)]
        return best[1]

    def _realize(self, order, world, speed, meters, deadline):
        routes = self._routes(order, speed, meters)
        trucks = []
        covered = []
        total = 0.0
        for index, route in enumerate(routes):
            if index >= world.n_trucks:
                break
            ground, flies, cost, _regret, _value = pack_route(route, world, speed, meters)
            total += cost
            stops = [Stop(cid, True) for cid in ground]
            sorties = []
            for bundle, recovery in flies:
                if recovery not in ground:
                    continue
                rec_i = ground.index(recovery)
                bound = _bind_sortie_path(
                    world, stops, rec_i, speed, deadline, mileage_ratio=0.5,
                )
                if bound is None:
                    continue
                arc_id, mileage = bound
                sorties.append(Sortie(0, list(bundle), rec_i, arc_id, mileage, rec_i, False))
                covered.extend(bundle)
            covered.extend(ground)
            trucks.append(TruckRoute(index, stops, sorties))
        while len(trucks) < world.n_trucks:
            trucks.append(TruckRoute(len(trucks), [], []))
        if set(covered) != set(order) or len(covered) != len(set(covered)):
            return None, inf
        plan = Plan(self.method, world.instance_name, world.seed, trucks)
        ind = _evaluate(plan, world, speed, self.method, deadline)
        if not ind.result.feasible:
            plain = []
            for index, route in enumerate(routes):
                if index >= world.n_trucks:
                    break
                plain.append(TruckRoute(index, [Stop(cid, True) for cid in route], []))
            while len(plain) < world.n_trucks:
                plain.append(TruckRoute(len(plain), [], []))
            ind = _evaluate(Plan(self.method, world.instance_name, world.seed, plain), world, speed, self.method, deadline)
        cost = ind.result.raw_cost if ind.result.feasible else inf
        return ind, cost
