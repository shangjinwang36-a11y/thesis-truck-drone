"""TRICAL：三历融合。本文的离线方法。

遗传算法、自适应大邻域、模因算法都是已经发表的算法类。
在它们后面再调用一次会合开约，只是多一个算子，对照臂同样能调用。

三历融合的状态不是客户排列，也不是算子权重。
一次仿真同时给出三本日历：

- 卡车历：每个停靠的出发时刻，以及这个时刻落在哪个分时段。卡车行程用 IGP，慢时段更久。
- 无人机历：每份航次从本车弧上的哪个里程起飞、到本车后面哪个客户点接机、带了哪些不超过 4 kg 的客户。
- 停机坪历：同一辆车只有一个作业垫、两架无人机。接机窗口的裕度就是垫子被占用的松紧。

每一拍同时准备三种改法，都从这三本日历里读：

- 绑定：卡车历说这段路够无人机飞完，并且省下的工时和里程盖得过电费，就把一个轻货客户绑进空闲机位。
- 释放：停机坪历上裕度最小的那份航次，把客户放回这辆卡车。垫子太紧就不要继续占着。
- 前移：同一份紧航次，把弧上的放飞里程往前移一截，让无人机更早起飞，去错开垫子上的另一架。

三份候选都做全程仿真。只提交费用最低、并且真的优于当前方案的那一份。
没有一份更好，就把这次改动记入禁忌，下一拍换另一份。三种都走不通，才做一次共用的结构重启，换卡车骨架，清空禁忌。

绑定用的时间检查是共用函数。三历融合多出来的是：每一拍必须同时看见卡车历、无人机历和停机坪历，再在三种改法里只留一个。
"""
from __future__ import annotations

from random import Random
from time import perf_counter

from .aerial_insert import improve_air_insertions
from .construct import build_plan
from .deadline import DeadlineExceeded, check_deadline
from .hgs import _deadline_stub, _empty_plan, _evaluate, _rank_key
from .plan import Plan, Sortie, TruckRoute
from .rendezvous import _dissolve_sortie, _slack, apply_rendezvous
from .search_budget import SearchRecord, Stage, spend_search_budget
from .shared_search import rebind_plan, structural_restart
from .speeds import SpeedModel


def choose_fused(incumbent_rank, trials):
    """三份仿真里只留严格优于当前方案的那一份。没有则这一拍不提交。"""
    winner = None
    for kind, rank in trials:
        if rank < incumbent_rank and (winner is None or rank < winner[1]):
            winner = (kind, rank)
    if winner is None:
        return None
    return winner[0]


class TriCal:
    def __init__(self, world, seed, start=None, method_name=None):
        self.world = world
        self.start = start
        self.method = method_name or "TRICAL"
        self.rng = Random(seed)
        self.record = SearchRecord()
        self.tabu = set()
        self.current = None
        self.steps = 0
        self.bound = 0
        self.released = 0
        self.shifted = 0
        self.shared_restarts = 0
        self.joint_calls = 0
        self.keep_sorties = True
        self.distance = "road"
        self.use_joint = True
        self.use_restart = True
        self.use_rendezvous = True
        self.refine_departures = True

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
                self._ensure(world, speed, stage.main_end)
                while perf_counter() < stage.main_end:
                    check_deadline(stage.main_end)
                    stage.keep_sorties = False
                    stage.try_escape()
                    self._step(world, speed, stage.main_end)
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

    def _step(self, world, speed, deadline):
        holder = self.record.best if self.record.best is not None else self.current
        plan, result = holder.plan, holder.result
        if not result.feasible:
            self._restart(plan, world, speed, deadline)
            return
        drafts = []
        found = apply_rendezvous(plan, result, world, speed, deadline, self.rng, skip=self.tabu)
        if found is not None:
            drafted, key = found
            drafts.append((key, drafted))
        tight = _tightest(plan, result, self.tabu)
        if tight is not None:
            truck, sortie, key = tight
            released = _dissolve_sortie(plan, truck, sortie, world, speed, deadline)
            if released is not None:
                drafts.append((key, released))
            shifted = _shift_earlier(plan, truck, sortie, world)
            if shifted is not None:
                drafts.append((("shift", key[1], key[2]), shifted))
        if not drafts:
            self._restart(plan, world, speed, deadline)
            return
        incumbent = _rank_key(holder)
        scored = []
        evaluated = []
        for key, draft in drafts:
            check_deadline(deadline)
            ind = _evaluate(draft, world, speed, self.method, deadline)
            self.joint_calls += 1
            evaluated.append((key, ind))
            if ind.result.feasible:
                scored.append((key, _rank_key(ind)))
        self.steps += 1
        chosen = choose_fused(incumbent, [(key, rank) for key, rank in scored])
        if chosen is None:
            for key, _ind in evaluated:
                self.tabu.add(key)
            if len(self.tabu) > 12:
                self._restart(plan, world, speed, deadline)
            return
        for key, ind in evaluated:
            if key == chosen and (self.current is None or _rank_key(ind) < _rank_key(self.current)):
                self.current = ind
        if chosen[0] == "bind":
            self.bound += 1
        elif chosen[0] == "shift":
            self.shifted += 1
        else:
            self.released += 1
        self.tabu.clear()

    def _restart(self, plan, world, speed, deadline):
        if not self.use_restart:
            return
        rebuilt, _scored, _meta = structural_restart(
            plan, world, speed, deadline, self.rng, keep_sorties=False,
        )
        self.shared_restarts += 1
        self.joint_calls += 1
        ind = _evaluate(rebuilt, world, speed, self.method, deadline)
        if self.current is None or _rank_key(ind) < _rank_key(self.current):
            self.current = ind
        self.tabu.clear()


def _tightest(plan, result, tabu):
    worst = None
    for truck in plan.trucks:
        for sortie in truck.sorties:
            if not truck.stops or not 0 <= sortie.recovery_index < len(truck.stops):
                continue
            recovery = truck.stops[sortie.recovery_index].customer_id
            slack = _slack(result, truck.truck_id, recovery, sortie.drone_slot)
            if slack is None:
                continue
            key = ("release", tuple(sortie.customers), recovery)
            if key in tabu:
                continue
            if worst is None or slack < worst[0]:
                worst = (slack, truck, sortie, key)
    if worst is None:
        return None
    return worst[1], worst[2], worst[3]


def _shift_earlier(plan, truck, sortie, world):
    arc = world.network.arcs.get(sortie.launch_arc)
    if arc is None or arc.length_m <= 1.0:
        return None
    ratio = min(0.95, max(0.05, sortie.launch_mileage / arc.length_m - 0.15))
    mileage = arc.length_m * ratio
    if abs(mileage - sortie.launch_mileage) <= 1.0:
        return None
    updated = []
    for item in truck.sorties:
        if item is sortie:
            updated.append(Sortie(
                item.drone_slot, list(item.customers), item.launch_leg, item.launch_arc,
                mileage, item.recovery_index, item.swap_before,
            ))
        else:
            updated.append(item)
    replacement = TruckRoute(truck.truck_id, list(truck.stops), updated, dict(truck.waits))
    trucks = [replacement if item.truck_id == truck.truck_id else item for item in plan.trucks]
    return Plan(plan.method, plan.instance, plan.seed, trucks)
