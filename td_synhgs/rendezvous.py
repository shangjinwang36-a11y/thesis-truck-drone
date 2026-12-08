"""TD-RCF：会合契约融合。本文的离线方法。

一辆卡车、两架无人机、弧上放飞、只在本车后续客户点接机、航次合计不超过 4 kg。
卡车走路面，速度按钟点分段，并且满足 FIFO：同一段路，8 点出发比 10 点出发花更久。
无人机直线巡航，速度不随路面变化。于是同一条会合能不能成立，取决于卡车出发时所在的时段。

慢时段有两件同时发生的事。卡车绕开一个轻货客户要花更长的工时，所以把这个客户交给无人机更值钱。
卡车开到下一个接机点也更慢，无人机就有更宽的时间把货送完再回来。
快时段相反：卡车自己送并不贵，开到接机点却更快，航次更容易赶不上。

遗传算法搜的是客户排列。Q 学习搜的是「下一步用 12 个破坏算子里的哪一个」。
两者都把上面这件时段和会合的事留在仿真器内部，搜索状态里看不见。

这里的一个动作就是一份会合契约，三件事一起改，不能拆开：

- 开约。指定本车的一名轻货客户，以及他后面的某一个本车客户点作为接机点。
  先用分时行程时间检查：无人机沿直线飞到客户再飞到接机点的时间，不得超过卡车沿路网从放飞一侧开到接机点的时间加站内可等待时间。
  检查通过，才按卡车省下的里程和工时、减去电费，给这份契约一个价值。价值最高的一份才拿去真的剥成航次。
- 续约。已有航次的接机裕度还够再飞一个轻货客户，并且加上以后仍不超过 4 kg，就把该客户并进这份契约。
- 解约。自由流里接机裕度已经低于告警的航次，把客户放回这辆卡车的地面停靠。

契约没有通过全程仿真、整班费用没有下降，就不提交。失败的契约记下来，同一阶段不再重复。
全部契约都试过仍没有正价值时，才做一次共用的结构重启，换卡车骨架后把失败记录清掉。

放飞弧、接机点、4 kg、本车回收这些几何，用的是构造层里大家都能调用的同一批函数。
本方法决定的是哪一份契约值得打开。TD-SynHGS 的种群和 Fan-Q 的 Q 表都不读这份契约价值。
"""
from __future__ import annotations

from math import hypot
from random import Random
from time import perf_counter

from .aerial_insert import improve_air_insertions
from .construct import _append_at, _peel_at, _rebind_sorties, build_plan
from .deadline import DeadlineExceeded, check_deadline
from .hgs import _deadline_stub, _empty_plan, _evaluate, _rank_key
from .physics import cruise_kwh, igp_travel_time
from .plan import Plan, Stop, TruckRoute
from .recovery import remap_sorties_after_insert
from .search_budget import SearchRecord, Stage, spend_search_budget
from .shared_search import rebind_plan, road_meters, structural_restart
from .speeds import SpeedModel


def truck_seconds(distance_m: float, depart_s: float, speed: SpeedModel) -> float:
    """这段路从 depart_s 开出，按支路分时车速走完要多久。慢时段更久。"""
    if distance_m <= 0.0:
        return 0.0
    return igp_travel_time(
        depart_s, distance_m, lambda t: speed.change_at("branch", t),
    )


def igp_rendezvous_holds(
    gap_m: float,
    drone_m: float,
    depart_s: float,
    speed: SpeedModel,
    params,
    deliveries: int = 1,
) -> bool:
    """无人机能否在卡车按 IGP 开到本车接机点之前赶到。慢时段同一段路更容易成立。"""
    if gap_m <= 1.0 or drone_m < 0.0 or deliveries < 1:
        return False
    gap_s = truck_seconds(gap_m, depart_s, speed)
    drone_s = drone_m / params.drone_mps + deliveries * params.drone_delivery_s
    return drone_s <= gap_s + params.extra_dwell_s


def open_contract_value(
    detour_m: float,
    gap_m: float,
    drone_m: float,
    depart_s: float,
    speed: SpeedModel,
    params,
    mass_kg: float,
) -> float | None:
    """契约价值，单位与整班费用相同。会合时间不够时没有价值。

    卡车时间用分时行程。无人机时间用直线距离除以巡航速度，再加一次配送。
    慢时段把同一段路的卡车时间拉长，省下的工时更多，会合也更容易成立。
    """
    if detour_m <= 1.0 or not igp_rendezvous_holds(gap_m, drone_m, depart_s, speed, params, 1):
        return None
    saved_s = truck_seconds(detour_m, depart_s, speed)
    km = detour_m / 1000.0
    truck_money = (params.cost_truck_per_km + params.cost_fuel_per_km) * km
    labor = params.cost_labor_per_hour * saved_s / 3600.0
    energy = cruise_kwh(drone_m, mass_kg, params)
    electricity = params.cost_elec_per_kwh * energy / params.charge_efficiency
    return truck_money + labor - electricity


def _xy(world, ident: int) -> tuple[float, float]:
    if ident == 0:
        return world.depot_xy
    customer = world.customers[ident]
    return customer.x, customer.y


def _straight(world, left: int, right: int) -> float:
    ax, ay = _xy(world, left)
    bx, by = _xy(world, right)
    return hypot(ax - bx, ay - by)


def _road(table, left: int, right: int) -> float:
    return table.get(left, {}).get(right, float("inf"))


def apply_rendezvous(plan, result, world, speed, deadline, rng, skip=()):
    """共用的分时会合开约。返回新计划，或没有正价值契约时返回 None。

    这是一个算子，不是算法。TD-SynHGS、ALNS-AW、Fan-Q 和本文方法都可以调用。
    调用方只用仿真结果决定收不收。
    """
    from .construct import _peel_at
    from .shared_search import road_meters

    if result is None or not result.feasible:
        return None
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
            if ("bind", stop.customer_id, recovery) in skip:
                continue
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
    drafted = _peel_at(plan, truck, index, world, speed, deadline, recovery_index=rec, rng=rng)
    if drafted is None:
        return None
    return drafted, ("bind", truck.stops[index].customer_id, truck.stops[rec].customer_id)


def _departures(result) -> dict:
    found = {}
    for trace in result.traces:
        if trace.kind == "customer" and trace.customer_id is not None:
            found[(trace.truck_id, trace.customer_id)] = trace.departure_s
    return found


def _slack(result, truck_id: int, customer_id: int, slot: int) -> float | None:
    best = None
    for trace in result.traces:
        if trace.truck_id != truck_id or trace.customer_id != customer_id:
            continue
        for window in trace.window:
            if window.get("drone_slot") != slot:
                continue
            slack = window["U"] - window["r"]
            best = slack if best is None else min(best, slack)
    return best


class RendezvousFusion:
    def __init__(self, world, seed, start=None, method_name=None):
        self.world = world
        self.start = start
        self.method = method_name or "TD-RCF"
        self.rng = Random(seed)
        self.record = SearchRecord()
        self.blocked: set = set()
        self.moves = 0
        self.opened = 0
        self.extended = 0
        self.dissolved = 0
        self.shared_restarts = 0
        self.joint_calls = 0
        self.current = None
        self.base = None
        self.keep_sorties = True
        self.distance = "road"
        self.use_joint = True
        self.use_restart = True
        self.refine_departures = True

    def shared_layer(self) -> dict:
        return dict(
            retain=bool(self.keep_sorties),
            road_insertion=self.distance == "road",
            joint_rebuild=bool(self.use_joint),
            structural_restart=bool(self.use_restart),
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
                self._ensure(world, speed, stage.main_end)
                while perf_counter() < stage.main_end:
                    check_deadline(stage.main_end)
                    stage.keep_sorties = False
                    stage.try_escape()
                    self._move(world, speed, stage.main_end)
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
        if self.current is not None:
            return
        if self.start is not None:
            prepared = rebind_plan(self.start, world, speed, deadline)
        else:
            prepared = build_plan(world, self.method, self.rng, peel=True, deadline=deadline)
        self.current = _evaluate(prepared, world, speed, self.method, deadline)

    def _move(self, world, speed, deadline):
        holder = self.base if self.base is not None else (
            self.record.best if self.record.best is not None else self.current
        )
        plan, result = holder.plan, holder.result
        meters = road_meters(world, deadline)
        before = result.raw_cost if result.feasible else None
        produced = self._open(plan, result, world, speed, meters, deadline)
        kind = "open"
        if produced is None:
            produced = self._extend(plan, result, world, speed, deadline)
            kind = "extend"
        if produced is None:
            produced = self._dissolve(plan, result, world, speed, deadline)
            kind = "dissolve"
        if produced is None:
            if not self.use_restart:
                return
            rebuilt, _scored, _meta = structural_restart(
                plan, world, speed, deadline, self.rng, keep_sorties=False,
            )
            self.shared_restarts += 1
            self.joint_calls += 1
            produced = (rebuilt, None)
            kind = "restart"
        edited, key = produced
        ind = _evaluate(edited, world, speed, self.method, deadline)
        if kind == "restart" and ind.result.feasible:
            self.base = ind
            self.blocked.clear()
        self.moves += 1
        self.joint_calls += 1
        improved = (
            ind.result.feasible and self.record.best is not None
            and (before is None or self.record.best.result.raw_cost < before - 1e-9)
        )
        if improved and kind == "open":
            self.opened += 1
        elif improved and kind == "extend":
            self.extended += 1
        elif improved and kind == "dissolve":
            self.dissolved += 1
        elif key is not None:
            self.blocked.add(key)
        if self.current is None or _rank_key(ind) < _rank_key(self.current):
            self.current = ind

    def _open(self, plan, result, world, speed, meters, deadline):
        depart = _departures(result)
        ranked = []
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
                detour = _road(meters, prev, stop.customer_id) + _road(meters, stop.customer_id, nxt) - _road(meters, prev, nxt)
                when = 0.0 if index == 0 else depart.get((truck.truck_id, prev), 0.0)
                for ahead in (1, 2):
                    rec = index + ahead
                    if rec >= len(stops) or not stops[rec].ground:
                        continue
                    recovery = stops[rec].customer_id
                    key = (stop.customer_id, recovery, "open")
                    if key in self.blocked:
                        continue
                    gap = _road(meters, prev, recovery)
                    drone = _straight(world, prev, stop.customer_id) + _straight(world, stop.customer_id, recovery)
                    value = open_contract_value(
                        detour, gap, drone, when, speed, world.params, mass,
                    )
                    if value is None or value <= 0.0:
                        continue
                    ranked.append((value, truck.truck_id, index, rec, key))
        ranked.sort(reverse=True)
        for _value, truck_id, index, rec, key in ranked:
            check_deadline(deadline)
            truck = next(item for item in plan.trucks if item.truck_id == truck_id)
            # 停靠表在前面的失败尝试里不会被改，因为失败的 _peel_at 返回新计划或空。
            if index >= len(truck.stops) or rec >= len(truck.stops):
                self.blocked.add(key)
                continue
            trial = _peel_at(
                plan, truck, index, world, speed, deadline,
                recovery_index=rec, rng=self.rng,
            )
            if trial is None:
                self.blocked.add(key)
                continue
            return trial, key
        return None

    def _extend(self, plan, result, world, speed, deadline):
        ranked = []
        for truck in plan.trucks:
            for sortie in truck.sorties:
                if not truck.stops or not 0 <= sortie.recovery_index < len(truck.stops):
                    continue
                recovery = truck.stops[sortie.recovery_index].customer_id
                slack = _slack(result, truck.truck_id, recovery, sortie.drone_slot)
                if slack is None or slack <= 0.0:
                    continue
                load = sum(world.mass(cid) for cid in sortie.customers)
                last = sortie.customers[-1]
                for index, stop in enumerate(truck.stops):
                    if not stop.ground:
                        continue
                    mass = world.mass(stop.customer_id)
                    if load + mass > world.params.drone_kg + 1e-9:
                        continue
                    key = (stop.customer_id, recovery, "extend")
                    if key in self.blocked:
                        continue
                    extra = _straight(world, last, stop.customer_id) + _straight(world, stop.customer_id, recovery)
                    extra_s = extra / world.params.drone_mps + world.params.drone_delivery_s
                    if extra_s > slack:
                        continue
                    ranked.append((slack - extra_s, truck.truck_id, index, sortie, key))
        ranked.sort(reverse=True)
        for _room, truck_id, index, sortie, key in ranked:
            check_deadline(deadline)
            truck = next(item for item in plan.trucks if item.truck_id == truck_id)
            if index >= len(truck.stops):
                self.blocked.add(key)
                continue
            trial = _append_at(plan, truck, index, sortie, world, speed, deadline, self.rng)
            if trial is None:
                self.blocked.add(key)
                continue
            return trial, key
        return None

    def _dissolve(self, plan, result, world, speed, deadline):
        worst = None
        free = max(factor for _a, _b, factor in world.params.speed_factors)
        for truck in plan.trucks:
            for sortie in truck.sorties:
                if not truck.stops or not 0 <= sortie.recovery_index < len(truck.stops):
                    continue
                recovery = truck.stops[sortie.recovery_index].customer_id
                slack = _slack(result, truck.truck_id, recovery, sortie.drone_slot)
                if slack is None:
                    continue
                when = 0.0
                for trace in result.traces:
                    if trace.truck_id == truck.truck_id and trace.customer_id == recovery:
                        when = trace.departure_s
                        break
                if world.params.period_factor(when) + 1e-9 < free:
                    continue
                if slack >= world.params.slack_trigger_s:
                    continue
                key = (tuple(sortie.customers), recovery, "dissolve")
                if key in self.blocked:
                    continue
                if worst is None or slack < worst[0]:
                    worst = (slack, truck.truck_id, sortie, key)
        if worst is None:
            return None
        _slack_s, truck_id, sortie, key = worst
        truck = next(item for item in plan.trucks if item.truck_id == truck_id)
        trial = _dissolve_sortie(plan, truck, sortie, world, speed, deadline)
        if trial is None:
            self.blocked.add(key)
            return None
        return trial, key


def _dissolve_sortie(plan, truck, sortie, world, speed, deadline):
    """把这份契约的客户放回本车地面停靠，其他航次仍只在本车接机。"""
    stops = list(truck.stops)
    kept = [item for item in truck.sorties if item is not sortie]
    insert_at = min(max(sortie.recovery_index, 0), len(stops))
    for cid in reversed(list(sortie.customers)):
        if any(stop.customer_id == cid for stop in stops):
            continue
        stops.insert(insert_at, Stop(cid, True))
        kept = remap_sorties_after_insert(kept, insert_at - 1)
    rebound = _rebind_sorties(world, stops, kept, speed, deadline)
    if rebound is None:
        return None
    replacement = TruckRoute(truck.truck_id, stops, rebound, dict(truck.waits))
    trucks = [replacement if item.truck_id == truck.truck_id else item for item in plan.trucks]
    return Plan(plan.method, plan.instance, plan.seed, trucks)
