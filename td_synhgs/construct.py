"""构造初始车机分工，以及班前航次的系统强化。

搜索变量仍是客户顺序与车机分工。航次不是在卡车路线排完之后偶尔剥一两个，
而是初始解和邻域里的常规部分：在载荷、电量、储备和接机窗允许时，把客户
放进所属卡车的航次，接机只在本车客户点，必要时可折返已访问客户点再停一次。
"""

from __future__ import annotations

import math
import random

from collections import Counter

from .deadline import check_deadline
from .plan import Plan, Sortie, Stop, TruckRoute, World, retarget_sorties_after_stop_removal
from .recovery import (
    RecoveryTarget,
    apply_recovery,
    iter_recovery_targets,
    remap_waits_after_remove,
)
from .routing import shortest_path
from .simulate import simulate
from .speeds import SpeedEvent, SpeedModel

# 一次求解过程中的航次邻域计数。费用公式不变，只记录试了多少、多少可行、多少更便宜。
LAST_SEARCH_STATS: "SearchStats | None" = None

_REJECT_PRIORITY = (
    "recovery_stop",
    "launch_not_on_path",
    "launch_mileage",
    "launch_after_recovery",
    "drone_payload",
    "energy_reserve",
    "window",
    "operation_pad",
    "drone_slot",
    "drone_busy",
    "drone_not_recovered",
    "dwell",
    "horizon",
    "unreachable",
    "truck_capacity",
    "cross_truck",
    "double_served",
    "unserved_customer",
)


class SearchStats:
    """班前航次邻域的尝试、可行、改善和拒绝原因。"""

    def __init__(self) -> None:
        self.attempts: Counter = Counter()
        self.feasible: Counter = Counter()
        self.better: Counter = Counter()
        self.accepted: Counter = Counter()
        self.rejected: Counter = Counter()

    def record(self, kind: str, scored, better: bool) -> None:
        self.attempts[kind] += 1
        if scored is None:
            self.rejected[(kind, "construct")] += 1
            return
        if not scored.feasible:
            self.rejected[(kind, primary_reject_reason(scored.violations))] += 1
            return
        self.feasible[kind] += 1
        if better:
            self.better[kind] += 1
        else:
            self.rejected[(kind, "cost")] += 1

    def as_dict(self) -> dict:
        kinds = ("peel", "append", "merge", "relocate", "launch")
        rows = {}
        for kind in kinds:
            rows[kind] = {
                "attempts": int(self.attempts[kind]),
                "feasible": int(self.feasible[kind]),
                "better": int(self.better[kind]),
                "accepted": int(self.accepted[kind]),
                "rejected": {
                    reason: int(n)
                    for (k, reason), n in sorted(self.rejected.items())
                    if k == kind
                },
            }
        return rows


def primary_reject_reason(violations: list[str]) -> str:
    found = set(violations)
    for name in _REJECT_PRIORITY:
        if name in found:
            return name
    return violations[0] if violations else "unknown"


def format_search_stats(stats: SearchStats | None) -> str:
    if stats is None:
        return "无航次邻域计数"
    labels = {
        "peel": "剥航次",
        "append": "并入航次",
        "merge": "合并航次",
        "relocate": "改接机点",
        "launch": "改放飞点",
        "cost": "成本变差",
        "construct": "构造失败",
        "energy_reserve": "能耗",
        "window": "时窗",
        "operation_pad": "起降位",
        "drone_slot": "机位",
        "launch_mileage": "放飞里程",
        "launch_not_on_path": "放飞不在路径上",
        "launch_after_recovery": "放飞晚于接机",
        "recovery_stop": "接机下标",
        "drone_payload": "负荷",
        "drone_busy": "无人机未回",
        "drone_not_recovered": "未接回",
        "dwell": "停靠时限",
        "horizon": "班次时限",
        "unreachable": "不可达",
    }
    lines = []
    for kind, row in stats.as_dict().items():
        if row["attempts"] == 0 and not row["rejected"]:
            continue
        reject = ", ".join(
            f"{labels.get(reason, reason)} {n}" for reason, n in row["rejected"].items()
        ) or "无"
        lines.append(
            f"{labels.get(kind, kind)}：尝试 {row['attempts']}，可行 {row['feasible']}，"
            f"优于当前 {row['better']}，采纳 {row['accepted']}；拒绝 {reject}"
        )
    return "\n".join(lines) if lines else "没有航次邻域尝试"


def aerial_count(plan: Plan) -> int:
    return sum(len(sortie.customers) for truck in plan.trucks for sortie in truck.sorties)


def sortie_count(plan: Plan) -> int:
    return sum(len(truck.sorties) for truck in plan.trucks)


def build_plan(
    world: World,
    method: str,
    rng: random.Random,
    peel: bool = True,
    deadline: float | None = None,
    stats: SearchStats | None = None,
) -> Plan:
    angle0 = rng.random() * math.tau
    ordered = sorted(
        world.customers.values(),
        key=lambda c: (math.atan2(c.y - world.depot_xy[1], c.x - world.depot_xy[0]) + angle0) % math.tau,
    )
    if rng.random() < 0.5:
        ordered.reverse()
    chunks = _chunks(ordered, world.n_trucks)
    trucks = []
    for truck_id, group in enumerate(chunks):
        sequence = _nearest(group, world, rng)
        route = TruckRoute(truck_id, [Stop(c.ident, True) for c in sequence], [])
        trucks.append(route)
    plan = Plan(method, world.instance_name, world.seed, trucks)
    # 卡车顺序和航次分工在同一次构造里完成：先排各车客户，再把负荷、电量、
    # 接机窗和连续弧放飞都允许、且不比纯卡车更差的客户放进航次。
    if peel:
        plan = intensify_sorties(plan, world, rng, deadline=deadline, max_evals=420, stats=stats)
    return plan


def _chunks(ordered, n_trucks: int):
    chunks = [[] for _ in range(n_trucks)]
    if not ordered:
        return chunks
    for index, cust in enumerate(ordered):
        start = math.floor(index * n_trucks / len(ordered))
        chunks[min(n_trucks - 1, start)].append(cust)
    for bucket in chunks:
        if bucket:
            continue
        donor = max(chunks, key=len)
        if len(donor) <= 1:
            break
        bucket.append(donor.pop())
    return chunks


def _nearest(group, world: World, rng: random.Random):
    left = list(group)
    rng.shuffle(left)
    if not left:
        return []
    seq = [left.pop(int(rng.random() * len(left)) if rng.random() < 0.3 else 0)]
    while left:
        last = seq[-1]
        left.sort(key=lambda c: (c.x - last.x) ** 2 + (c.y - last.y) ** 2)
        seq.append(left.pop(0))
    return seq


def _peel_sorties(plan: Plan, world: World, rng: random.Random, attempts: int, deadline: float | None = None) -> Plan:
    """兼容旧接口：按给定次数做航次强化。"""
    return intensify_sorties(plan, world, rng, deadline=deadline, max_evals=max(12, attempts))


def intensify_sorties(
    plan: Plan,
    world: World,
    rng: random.Random,
    deadline: float | None = None,
    max_evals: int = 80,
    stats: SearchStats | None = None,
    keep_flights=(),
) -> Plan:
    """用剥航次、并入、合并、改放飞/接机，把航次收到局部最优。

    每一轮在同一批候选里取可行且成本最好的一步，而不是碰到第一个几何上
    省路的剥航次就停。只接受可行且不比当前更差的方案；成本实质相同时，
    保留空运客户更多的方案。不改成本公式，也不设空运名额。
    """
    if stats is None:
        stats = SearchStats()
    speed = SpeedModel(world.params)
    current = plan
    score = simulate(current, world, speed, deadline=deadline)
    evals = 0

    def score_trial(kind: str, trial: Plan | None):
        nonlocal evals
        if trial is None:
            stats.record(kind, None, False)
            return None
        # 航次键被拆掉，或几何在进入最短路之前就已经非法：不再做这次仿真。
        from .shared_search import should_skip_simulation
        if should_skip_simulation(trial, world, keep_flights):
            stats.record(kind, None, False)
            return None
        if evals >= max_evals:
            return "budget"
        check_deadline(deadline)
        evals += 1
        scored = simulate(trial, world, speed, deadline=deadline)
        better = _prefer(scored, trial, score, current)
        stats.record(kind, scored, better)
        return trial, scored, better

    def best_of(kind: str, trials: list[Plan | None]) -> bool:
        nonlocal current, score
        chosen: Plan | None = None
        chosen_score = None
        for trial in trials:
            judged = score_trial(kind, trial)
            if judged is None or judged == "budget":
                continue
            trial, scored, better = judged
            if not better:
                continue
            if chosen is None or _prefer(scored, trial, chosen_score, chosen):
                chosen, chosen_score = trial, scored
        if chosen is None:
            return False
        current, score = chosen, chosen_score
        stats.accepted[kind] += 1
        return True

    while evals < max_evals:
        check_deadline(deadline)
        def accept(trial: Plan, scored, kind: str) -> None:
            nonlocal current, score
            current, score = trial, scored
            stats.accepted[kind] += 1

        if _accept_peel_chunks(current, world, speed, deadline, rng, score_trial, accept):
            continue
        if best_of("append", _append_candidates(current, world, speed, deadline, limit=6)):
            continue
        if best_of("merge", _merge_candidates(current, world, speed, deadline, limit=4)):
            continue
        if best_of("relocate", _relocate_candidates(current, world, speed, deadline, limit=4)):
            continue
        if best_of("launch", _launch_shift_candidates(current, world, speed, deadline, limit=4)):
            continue
        break
    return current


def _accept_peel_chunks(current, world, speed, deadline, rng, score_trial, accept) -> bool:
    """按绕路节省从高到低逐个剥航次，采纳第一个可行且不更差的。

    电量不够时再试一次放飞前换电；时窗不够时把放飞段提前一截。都仍在本车路径上。
    """
    for _saving, truck, index in _peel_specs(current, world, rng):
        check_deadline(deadline)
        variants = [_peel_at(current, truck, index, world, speed, deadline=deadline)]
        judged = score_trial("peel", variants[0])
        if judged == "budget":
            return False
        if judged is not None and judged[2]:
            accept(judged[0], judged[1], "peel")
            return True
        reason = _reject_kind(judged)
        if reason == "energy_reserve":
            swapped = _with_new_sortie_swap(variants[0], truck.truck_id, world)
            judged = score_trial("peel", swapped)
            if judged == "budget":
                return False
            if judged is not None and judged[2]:
                accept(judged[0], judged[1], "peel")
                return True
            reason = _reject_kind(judged)
        if reason == "window":
            earlier = _peel_at(current, truck, index, world, speed, deadline=deadline, launch_back=1)
            judged = score_trial("peel", earlier)
            if judged == "budget":
                return False
            if judged is not None and judged[2]:
                accept(judged[0], judged[1], "peel")
                return True
            reason = _reject_kind(judged)
        if reason in {"window", "energy_reserve"}:
            for target in _peel_insertion_targets(truck, index, world)[:2]:
                inserted = _peel_at(
                    current, truck, index, world, speed, deadline=deadline, recovery_target=target
                )
                judged = score_trial("peel", inserted)
                if judged == "budget":
                    return False
                if judged is not None and judged[2]:
                    accept(judged[0], judged[1], "peel")
                    return True
    return False


def _reject_kind(judged) -> str:
    if judged is None or judged == "budget":
        return "none"
    _trial, scored, better = judged
    if better or scored.feasible:
        return "none"
    return primary_reject_reason(scored.violations)


def _with_new_sortie_swap(trial: Plan | None, truck_id: int, world: World) -> Plan | None:
    """给刚剥出的那一架航次在放飞前换电。备用电池用完就不再换。"""
    if trial is None:
        return None
    trucks = []
    changed = False
    for truck in trial.trucks:
        if truck.truck_id != truck_id or not truck.sorties:
            trucks.append(truck)
            continue
        used = sum(1 for sortie in truck.sorties if sortie.swap_before)
        last = truck.sorties[-1]
        if last.swap_before or used >= world.params.spare_batteries:
            trucks.append(truck)
            continue
        swapped = Sortie(
            last.drone_slot, list(last.customers), last.launch_leg, last.launch_arc,
            last.launch_mileage, last.recovery_index, True,
        )
        trucks.append(TruckRoute(truck.truck_id, list(truck.stops), [*truck.sorties[:-1], swapped], dict(truck.waits)))
        changed = True
    if not changed:
        return None
    return Plan(trial.method, trial.instance, trial.seed, trucks)


def _peel_insertion_targets(truck, index: int, world: World) -> list[RecoveryTarget]:
    """剥航次失败时，试着在队尾为接机插入一次已访问或尚未访问的客户停靠。"""
    owned = []
    for stop in truck.stops:
        if stop.customer_id in world.customers and stop.customer_id not in owned:
            owned.append(stop.customer_id)
    for sortie in truck.sorties:
        for cid in sortie.customers:
            if cid in world.customers and cid not in owned:
                owned.append(cid)
    peeled = truck.stops[index].customer_id
    if peeled in world.customers and peeled not in owned:
        owned.append(peeled)
    anchors = []
    last = len(truck.stops) - 1
    if last >= 0:
        anchors.append(last if index != last else last)  # 删除前的队尾；_peel_at 会按删除下标改写
    targets = []
    for insert_after in anchors:
        for cid in owned:
            if cid == truck.stops[index].customer_id and len(truck.stops) > 1:
                # 也可以回到被剥客户点接机，但优先用其他已走过或未走过的客户点。
                continue
            targets.append(RecoveryTarget("insert", cid, insert_after=insert_after))
    if peeled in world.customers:
        targets.append(RecoveryTarget("insert", peeled, insert_after=anchors[0] if anchors else -1))
    return targets[:6]


def _peel_specs(plan: Plan, world: World, rng: random.Random):
    ranked = []
    for truck in plan.trucks:
        if not truck.stops:
            continue
        for index, stop in enumerate(truck.stops):
            if not stop.ground:
                continue
            if world.mass(stop.customer_id) > world.params.drone_kg + 1e-9:
                continue
            saving = _skip_saving_m(world, truck.stops, index)
            ranked.append((saving, rng.random(), truck, index))
    ranked.sort(key=lambda item: (item[0], item[1]), reverse=True)
    return [(saving, truck, index) for saving, _tie, truck, index in ranked]


def _open_slot(sorties: list[Sortie], launch_leg: int, n_slots: int) -> int:
    """优先选在该放飞段上还没有未回收航次的机位。"""
    load = [0 for _ in range(n_slots)]
    for sortie in sorties:
        if not 0 <= sortie.drone_slot < n_slots:
            continue
        if sortie.launch_leg <= launch_leg <= sortie.recovery_index:
            load[sortie.drone_slot] += 1
    return min(range(n_slots), key=lambda i: (load[i], i))


def _append_candidates(plan: Plan, world: World, speed, deadline, limit: int) -> list[Plan | None]:
    ranked = []
    for truck in plan.trucks:
        if not truck.sorties:
            continue
        for index, stop in enumerate(truck.stops):
            if not stop.ground:
                continue
            mass = world.mass(stop.customer_id)
            if mass > world.params.drone_kg + 1e-9:
                continue
            cust = world.customers[stop.customer_id]
            for host in truck.sorties:
                if sum(world.mass(c) for c in host.customers) + mass > world.params.drone_kg + 1e-9:
                    continue
                near = min(
                    math.hypot(cust.x - world.customers[c].x, cust.y - world.customers[c].y)
                    for c in host.customers
                )
                ranked.append((near, truck, index, host))
    ranked.sort(key=lambda item: item[0])
    trials: list[Plan | None] = []
    seen = set()
    for _near, truck, index, host in ranked:
        key = (truck.truck_id, index, host.drone_slot, tuple(host.customers))
        if key in seen:
            continue
        seen.add(key)
        trials.append(_append_at(plan, truck, index, host, world, speed, deadline))
        if len(trials) >= limit:
            break
    return trials


def _merge_candidates(plan: Plan, world: World, speed, deadline, limit: int) -> list[Plan | None]:
    trials: list[Plan | None] = []
    for truck in plan.trucks:
        sorties = list(truck.sorties)
        for left in range(len(sorties)):
            for right in range(left + 1, len(sorties)):
                trials.append(_merge_pair(plan, truck, sorties[left], sorties[right], world, speed, deadline))
                if len(trials) >= limit:
                    return trials
    return trials


def _relocate_candidates(plan: Plan, world: World, speed, deadline, limit: int) -> list[Plan | None]:
    trials: list[Plan | None] = []
    for truck in plan.trucks:
        if not truck.stops or not truck.sorties:
            continue
        for sortie in truck.sorties:
            targets = iter_recovery_targets(truck, world, min_index=sortie.launch_leg, allow_insert=True)
            for target in targets:
                if target.kind == "existing" and target.index == sortie.recovery_index:
                    continue
                trials.append(_relocate_to(plan, truck, sortie, target, world, speed, deadline))
                if len(trials) >= limit:
                    return trials
    return trials


def _launch_shift_candidates(plan: Plan, world: World, speed, deadline, limit: int) -> list[Plan | None]:
    """把放飞段提前一截，仍在本车尚未驶过的连续弧上，接机点不变。"""
    trials: list[Plan | None] = []
    for truck in plan.trucks:
        for sortie in truck.sorties:
            if sortie.launch_leg <= 0:
                continue
            trials.append(_with_launch_leg(plan, truck, sortie, sortie.launch_leg - 1, world, speed, deadline))
            if len(trials) >= limit:
                return trials
    return trials


def _prefer(new_score, new_plan: Plan, old_score, old_plan: Plan, atol: float = 1e-4) -> bool:
    """可行且不更差时接受；成本实质相同则保留空运更多的方案。"""
    if not new_score.feasible:
        return False
    if not old_score.feasible:
        return True
    if new_score.cost + atol < old_score.cost:
        return True
    if new_score.cost <= old_score.cost + atol and aerial_count(new_plan) > aerial_count(old_plan):
        return True
    return False


def _skip_saving_m(world: World, stops: list[Stop], index: int) -> float:
    def xy(i: int | None):
        if i is None:
            return world.depot_xy
        cust = world.customers[stops[i].customer_id]
        return (cust.x, cust.y)

    prev = xy(index - 1 if index > 0 else None)
    here = xy(index)
    nxt = xy(index + 1 if index + 1 < len(stops) else None)
    def dist(a, b):
        return math.hypot(a[0] - b[0], a[1] - b[1])

    return dist(prev, here) + dist(here, nxt) - dist(prev, nxt)


def _peel_candidates(plan: Plan, world: World, speed, deadline, rng) -> list[Plan]:
    ranked: list[tuple[float, int, int, int]] = []
    for truck in plan.trucks:
        for index, stop in enumerate(truck.stops):
            if not stop.ground:
                continue
            if world.mass(stop.customer_id) > world.params.drone_kg + 1e-9:
                continue
            saving = _skip_saving_m(world, truck.stops, index)
            ranked.append((saving, rng.random(), truck.truck_id, index))
    ranked.sort(reverse=True)
    trials = []
    for _saving, _tie, truck_id, index in ranked:
        truck = next(t for t in plan.trucks if t.truck_id == truck_id)
        trial = _peel_at(plan, truck, index, world, speed, deadline, rng=rng)
        if trial is not None:
            trials.append(trial)
    return trials


def _closest_on_arc(arc, target: tuple[float, float]) -> tuple[float, float]:
    """弧上离目标最近、并且落在 (5%, 95%) 里程内的连续放飞点。返回 (里程, 距离)。"""
    dx = arc.x2 - arc.x1
    dy = arc.y2 - arc.y1
    span = dx * dx + dy * dy
    if span <= 1e-9:
        return arc.length_m * 0.5, math.hypot(target[0] - arc.x1, target[1] - arc.y1)
    fraction = ((target[0] - arc.x1) * dx + (target[1] - arc.y1) * dy) / span
    fraction = min(0.95, max(0.05, fraction))
    px = arc.x1 + fraction * dx
    py = arc.y1 + fraction * dy
    return fraction * arc.length_m, math.hypot(target[0] - px, target[1] - py)


def _bind_sortie_path(world, stops, launch_leg, speed, deadline=None, mileage_ratio=None, rng=None, target=None):
    if not 0 <= launch_leg < len(stops):
        return None
    path_origin = world.depot_node if launch_leg == 0 else world.customers[stops[launch_leg - 1].customer_id].node
    path_dest = world.customers[stops[launch_leg].customer_id].node
    path = shortest_path(world.network, path_origin, path_dest, 0.0, speed, deadline=deadline)
    if not path.ok or not path.arcs:
        return None
    if target is not None:
        best = None
        best_dist = float("inf")
        for arc_id in path.arcs:
            arc = world.network.arcs[arc_id]
            mileage, dist = _closest_on_arc(arc, target)
            if dist < best_dist:
                best = (arc_id, mileage)
                best_dist = dist
        return best
    arc_id = max(path.arcs, key=lambda ident: world.network.arcs[ident].length_m)
    arc = world.network.arcs[arc_id]
    if mileage_ratio is None:
        mileage_ratio = rng.uniform(0.2, 0.8) if rng is not None else 0.5
    mileage = arc.length_m * min(0.95, max(0.05, mileage_ratio))
    return arc_id, mileage


def _rebind_sorties(world, stops, sorties, speed, deadline=None, rng=None) -> list[Sortie] | None:
    rebound: list[Sortie] = []
    for sortie in sorties:
        if not 0 <= sortie.recovery_index < len(stops):
            return None
        if stops[sortie.recovery_index].customer_id not in world.customers:
            return None
        launch = max(0, sortie.launch_leg)
        if launch > sortie.recovery_index:
            return None
        target = None
        if sortie.customers:
            first = world.customers[sortie.customers[0]]
            target = (first.x, first.y)
        bound = _bind_sortie_path(world, stops, launch, speed, deadline, mileage_ratio=0.5, rng=rng, target=target)
        if bound is None and launch != sortie.recovery_index:
            # 不把放飞段强行改到接机点之前更早的下标；只在同一接机下标的路段上再试一次。
            bound = _bind_sortie_path(world, stops, sortie.recovery_index, speed, deadline, mileage_ratio=0.5, rng=rng, target=target)
            if bound is not None:
                launch = sortie.recovery_index
        if bound is None:
            return None
        arc_id, mileage = bound
        rebound.append(
            Sortie(sortie.drone_slot, list(sortie.customers), launch, arc_id, mileage, sortie.recovery_index, sortie.swap_before)
        )
    return rebound


def _default_recovery(stops, index) -> RecoveryTarget | None:
    """默认先用紧后的已有客户停靠；没有后续时用前一个已有停靠。不把接机改到仓库。"""
    if index + 1 < len(stops) and stops[index + 1].customer_id is not None:
        nxt = stops[index + 1]
        return RecoveryTarget("existing", nxt.customer_id, index=index + 1)
    if index > 0 and stops[index - 1].customer_id is not None:
        prev = stops[index - 1]
        return RecoveryTarget("existing", prev.customer_id, index=index - 1)
    return None


def _peel_at(plan: Plan, truck, index: int, world: World, speed, deadline=None, recovery_index=None, slot=None, rng=None, launch_back: int = 0, swap: bool = False, recovery_target: RecoveryTarget | None = None) -> Plan | None:
    if not 0 <= index < len(truck.stops) or not truck.stops:
        return None
    stop = truck.stops[index]
    if not stop.ground:
        return None
    if world.mass(stop.customer_id) > world.params.drone_kg + 1e-9:
        return None
    target = recovery_target
    if target is None and recovery_index is not None:
        if isinstance(recovery_index, RecoveryTarget):
            target = recovery_index
        elif 0 <= recovery_index < len(truck.stops):
            rec_stop = truck.stops[recovery_index]
            target = RecoveryTarget("existing", rec_stop.customer_id, index=recovery_index)
    if target is None:
        target = _default_recovery(truck.stops, index)
    if target is None:
        # 只剩本站或默认接机不可用时，在队尾插入一次已访问/本站客户点作为接机停靠。
        if len(truck.stops) == 1:
            target = RecoveryTarget("insert", stop.customer_id, insert_after=-1)
        else:
            anchor = len(truck.stops) - 2 if index == len(truck.stops) - 1 else len(truck.stops) - 1
            cid = truck.stops[0].customer_id if index != 0 else truck.stops[min(1, len(truck.stops) - 1)].customer_id
            target = RecoveryTarget("insert", cid, insert_after=anchor)
    # 先从路线上拿掉被剥走的地送停靠，再把接机目标改写到新下标。
    new_stops = [s for i, s in enumerate(truck.stops) if i != index]
    waits = remap_waits_after_remove(truck.waits, index)
    if target.kind == "existing":
        if target.index is None:
            return None
        if target.index == index:
            return None
        new_recovery = target.index if target.index < index else target.index - 1
        if not new_stops or not 0 <= new_recovery < len(new_stops):
            return None
        shifted = retarget_sorties_after_stop_removal(truck.sorties, index, len(new_stops))
        if shifted is None:
            return None
        shifted = _rebind_sorties(world, new_stops, shifted, speed, deadline, rng)
        if shifted is None:
            return None
        launch_leg = max(0, new_recovery - max(0, launch_back))
        if launch_leg > new_recovery:
            return None
        cust = world.customers[stop.customer_id]
        bound = _bind_sortie_path(world, new_stops, launch_leg, speed, deadline, mileage_ratio=0.5, target=(cust.x, cust.y))
        if bound is None:
            return None
        arc_id, mileage = bound
        if slot is None:
            slot = _open_slot(shifted, launch_leg, world.params.drones_per_truck)
        if swap:
            used = sum(1 for item in shifted if item.swap_before)
            if used >= world.params.spare_batteries:
                return None
        sortie = Sortie(slot, [stop.customer_id], launch_leg, arc_id, mileage, new_recovery, swap)
        replacement = TruckRoute(truck.truck_id, new_stops, [*shifted, sortie], waits)
        trial_trucks = [replacement if item.truck_id == truck.truck_id else item for item in plan.trucks]
        return Plan(plan.method, plan.instance, plan.seed, trial_trucks)

    # 插入折返/额外接机停靠。被剥停靠删掉之后，插入锚点要跟着前移。
    if target.insert_after is None:
        return None
    insert_after = target.insert_after
    if insert_after >= index:
        insert_after -= 1
    if not new_stops:
        insert_after = -1
    elif insert_after < -1 or insert_after >= len(new_stops):
        insert_after = len(new_stops) - 1
    from .recovery import insert_customer_stop, remap_sorties_after_insert, remap_waits_after_insert

    shifted = retarget_sorties_after_stop_removal(truck.sorties, index, max(0, len(new_stops)))
    if shifted is None:
        shifted = list(truck.sorties)
        # 原接机点被删且后面没有客户时，先留下改写，等插入新的接机停靠。
        kept = []
        for item in truck.sorties:
            launch = item.launch_leg
            recovery = item.recovery_index
            if recovery == index:
                recovery = insert_after + 1
            elif recovery > index:
                recovery -= 1
            if launch > index:
                launch -= 1
            elif launch == index:
                launch = max(0, min(launch, recovery))
            kept.append(Sortie(item.drone_slot, list(item.customers), max(0, launch), item.launch_arc, item.launch_mileage, recovery, item.swap_before))
        shifted = kept
    new_stops = insert_customer_stop(new_stops, insert_after, target.customer_id, ground=False)
    shifted = remap_sorties_after_insert(shifted, insert_after)
    waits = remap_waits_after_insert(waits, insert_after)
    new_recovery = insert_after + 1
    shifted = _rebind_sorties(world, new_stops, shifted, speed, deadline, rng)
    if shifted is None:
        return None
    launch_leg = max(0, min(new_recovery, new_recovery - max(0, launch_back)))
    cust = world.customers[stop.customer_id]
    bound = _bind_sortie_path(world, new_stops, launch_leg, speed, deadline, mileage_ratio=0.5, target=(cust.x, cust.y))
    if bound is None:
        return None
    arc_id, mileage = bound
    if slot is None:
        slot = _open_slot(shifted, launch_leg, world.params.drones_per_truck)
    if swap:
        used = sum(1 for item in shifted if item.swap_before)
        if used >= world.params.spare_batteries:
            return None
    sortie = Sortie(slot, [stop.customer_id], launch_leg, arc_id, mileage, new_recovery, swap)
    replacement = TruckRoute(truck.truck_id, new_stops, [*shifted, sortie], waits)
    trial_trucks = [replacement if item.truck_id == truck.truck_id else item for item in plan.trucks]
    return Plan(plan.method, plan.instance, plan.seed, trial_trucks)


def _try_peel_one(best: Plan, truck, world: World, rng: random.Random, speed, deadline=None) -> Plan | None:
    if not truck.stops:
        return None
    indices = [i for i, stop in enumerate(truck.stops) if stop.ground and world.mass(stop.customer_id) <= world.params.drone_kg + 1e-9]
    if not indices:
        return None
    index = rng.choice(indices)
    return _peel_at(best, truck, index, world, speed, deadline, rng=rng)


def _try_append_customer(best: Plan, truck, world: World, rng: random.Random, speed, deadline=None) -> Plan | None:
    """把一名仍由本车负责的客户并入已有航次。合计质量不得超过 4 kg，接机仍在本车客户点。"""
    if not truck.sorties:
        return None
    candidates = []
    for index, stop in enumerate(truck.stops):
        if not stop.ground:
            continue
        mass = world.mass(stop.customer_id)
        if mass > world.params.drone_kg + 1e-9:
            continue
        candidates.append((index, stop, mass))
    if not candidates:
        return None
    index, stop, mass = rng.choice(candidates)
    options = [s for s in truck.sorties if sum(world.mass(c) for c in s.customers) + mass <= world.params.drone_kg + 1e-9]
    if not options:
        return None
    host = rng.choice(options)
    return _append_at(best, truck, index, host, world, speed, deadline, rng)


def _append_at(best: Plan, truck, index: int, host, world: World, speed, deadline=None, rng=None) -> Plan | None:
    stop = truck.stops[index]
    mass = world.mass(stop.customer_id)
    if sum(world.mass(c) for c in host.customers) + mass > world.params.drone_kg + 1e-9:
        return None
    host_customers = list(host.customers)
    host_slot = host.drone_slot
    # 若并入的就是接机客户，卡车仍停该点接机，但不再做地面送货，避免同一单重复交付。
    keep_stop = 0 <= host.recovery_index < len(truck.stops) and (
        host.recovery_index == index or truck.stops[host.recovery_index].customer_id == stop.customer_id
    )
    waits = dict(truck.waits)
    if keep_stop:
        new_stops = list(truck.stops)
        rec_i = host.recovery_index
        if new_stops[rec_i].customer_id == stop.customer_id:
            rec = new_stops[rec_i]
            new_stops[rec_i] = type(rec)(rec.customer_id, False)
        new_recovery = rec_i
        shifted = list(truck.sorties)
    else:
        if len(truck.stops) < 2:
            return None
        new_stops = [s for i, s in enumerate(truck.stops) if i != index]
        waits = remap_waits_after_remove(truck.waits, index)
        shifted = retarget_sorties_after_stop_removal(truck.sorties, index, len(new_stops))
        if shifted is None:
            return None
        new_recovery = host.recovery_index if host.recovery_index < index else host.recovery_index - 1
        if not 0 <= new_recovery < len(new_stops):
            return None
    # 改写下标之后，按槽位和客户集合认宿主，不再拿改写前的 recovery_index 去比对。
    merged = []
    found = False
    for sortie in shifted:
        customers = list(sortie.customers)
        recovery = sortie.recovery_index
        launch = sortie.launch_leg
        is_host = (not found) and sortie.drone_slot == host_slot and customers == host_customers
        if is_host:
            customers = customers + [stop.customer_id]
            recovery = new_recovery
            launch = sortie.launch_leg
            if launch < 0 or launch > recovery:
                launch = recovery
            found = True
        if not 0 <= recovery < len(new_stops):
            return None
        merged.append(Sortie(sortie.drone_slot, customers, launch, sortie.launch_arc, sortie.launch_mileage, recovery, sortie.swap_before))
    if not found:
        return None
    rebound = _rebind_sorties(world, new_stops, merged, speed, deadline, rng)
    if rebound is None:
        return None
    replacement = TruckRoute(truck.truck_id, new_stops, rebound, waits)
    trial_trucks = [replacement if item.truck_id == truck.truck_id else item for item in best.trucks]
    return Plan(best.method, best.instance, best.seed, trial_trucks)


def _merge_pair(plan: Plan, truck, left: Sortie, right: Sortie, world: World, speed, deadline=None) -> Plan | None:
    """同一辆车上两条航次在载荷允许时合并；接机取较后的本车客户点。"""
    customers = list(left.customers) + list(right.customers)
    if sum(world.mass(c) for c in customers) - world.params.drone_kg > 1e-9:
        return None
    recovery = max(left.recovery_index, right.recovery_index)
    if not 0 <= recovery < len(truck.stops):
        return None
    launch = min(left.launch_leg, right.launch_leg, recovery)
    kept = [s for s in truck.sorties if s is not left and s is not right]
    kept.append(Sortie(left.drone_slot, customers, launch, left.launch_arc, left.launch_mileage, recovery, left.swap_before))
    rebound = _rebind_sorties(world, truck.stops, kept, speed, deadline)
    if rebound is None:
        return None
    replacement = TruckRoute(truck.truck_id, list(truck.stops), rebound, dict(truck.waits))
    trucks = [replacement if item.truck_id == truck.truck_id else item for item in plan.trucks]
    return Plan(plan.method, plan.instance, plan.seed, trucks)


def _try_merge_sorties(plan: Plan, world: World, rng: random.Random, speed, deadline=None) -> Plan | None:
    donors = [t for t in plan.trucks if len(t.sorties) >= 2]
    if not donors:
        return None
    truck = rng.choice(donors)
    left, right = rng.sample(list(truck.sorties), 2)
    return _merge_pair(plan, truck, left, right, world, speed, deadline)


def _relocate_to(plan: Plan, truck, sortie: Sortie, new_recovery, world: World, speed, deadline=None) -> Plan | None:
    """把接机改到已有客户停靠，或插入一次折返/额外客户停靠。不把放飞段强行前移。"""
    if isinstance(new_recovery, RecoveryTarget):
        target = new_recovery
    elif isinstance(new_recovery, int):
        if not 0 <= new_recovery < len(truck.stops) or new_recovery == sortie.recovery_index:
            return None
        target = RecoveryTarget("existing", truck.stops[new_recovery].customer_id, index=new_recovery)
    else:
        return None
    return apply_recovery(plan, truck.truck_id, sortie, target, world, _rebind_sorties, speed, deadline, keep_launch=False)


def _with_launch_leg(plan: Plan, truck, sortie: Sortie, new_launch: int, world: World, speed, deadline=None) -> Plan | None:
    if not 0 <= new_launch <= sortie.recovery_index:
        return None
    replaced = []
    for item in truck.sorties:
        if item is sortie:
            replaced.append(
                Sortie(item.drone_slot, list(item.customers), new_launch, item.launch_arc, item.launch_mileage, item.recovery_index, item.swap_before)
            )
        else:
            replaced.append(item)
    rebound = _rebind_sorties(world, truck.stops, replaced, speed, deadline)
    if rebound is None:
        return None
    replacement = TruckRoute(truck.truck_id, list(truck.stops), rebound, dict(truck.waits))
    trucks = [replacement if item.truck_id == truck.truck_id else item for item in plan.trucks]
    return Plan(plan.method, plan.instance, plan.seed, trucks)


def _try_relocate_recovery(plan: Plan, world: World, rng: random.Random, speed, deadline=None) -> Plan | None:
    """把尚未执行的航次改约到本车另一个客户停靠上，不跨车、不接到车场。"""
    donors = [t for t in plan.trucks if t.sorties and len(t.stops) >= 2]
    if not donors:
        return None
    truck = rng.choice(donors)
    sortie = rng.choice(truck.sorties)
    targets = iter_recovery_targets(truck, world, min_index=sortie.launch_leg, allow_insert=True)
    options = [t for t in targets if not (t.kind == "existing" and t.index == sortie.recovery_index)]
    if not options:
        return None
    return _relocate_to(plan, truck, sortie, rng.choice(options), world, speed, deadline)


def _merge_sorties_on_plan(plan: Plan, world: World, rng: random.Random) -> Plan | None:
    """供 HGS / Q-HGALNS 调用的合并入口。"""
    return _try_merge_sorties(plan, world, rng, SpeedModel(world.params))


def build_tight_sortie_case(world: World, rng: random.Random) -> tuple[Plan, tuple[SpeedEvent, ...]] | None:
    """找一个规划表下余电贴着储备的航次，再把放飞点前方的弧降到规划值的 75%。

    放飞点取离客户较近的弧上位置后，只接下一站往往余电还很宽。这里改接本车
    稍后的客户，并允许提前一个放飞段，才能把余电压到储备以上 0.02 kWh 以内。
    减速弧取卡车还没开过的那段，无人机本身不吃地面车速。
    """
    plan = build_plan(world, world.params.offline_name, rng, peel=False)
    speed = SpeedModel(world.params)
    for truck in plan.trucks:
        n_stops = len(truck.stops)
        for index in range(n_stops):
            if world.mass(truck.stops[index].customer_id) > world.params.drone_kg:
                continue
            recoveries = [r for r in range(index + 1, min(n_stops, index + 6))]
            for recovery in recoveries:
                for back in (1, 0, 2):
                    trial = _peel_at(
                        plan, truck, index, world, speed, recovery_index=recovery, launch_back=back, rng=rng
                    )
                    if trial is None:
                        continue
                    nominal = simulate(trial, world, speed)
                    margins = [tr.energy_margin_kwh for tr in nominal.traces if tr.energy_margin_kwh is not None]
                    if not nominal.feasible or not nominal.launches or not margins or min(margins) > 0.02:
                        continue
                    new_truck = next(t for t in trial.trucks if t.truck_id == truck.truck_id)
                    sortie = new_truck.sorties[-1]
                    origin = world.depot_node if sortie.launch_leg == 0 else world.customers[new_truck.stops[sortie.launch_leg - 1].customer_id].node
                    dest = world.customers[new_truck.stops[sortie.launch_leg].customer_id].node
                    path = shortest_path(world.network, origin, dest, 0.0, speed)
                    if not path.ok or not path.arcs:
                        continue
                    ahead = []
                    seen = False
                    for arc_id in path.arcs:
                        if arc_id == sortie.launch_arc:
                            seen = True
                        if seen:
                            ahead.append(arc_id)
                    group = tuple((ahead or list(path.arcs))[:6])
                    t_sep = nominal.launches[0]["t_sep"]
                    event = SpeedEvent(group, max(0.0, t_sep - 30.0), max(0.0, t_sep - 30.0) + 20.0 * 60.0, 0.75)
                    shocked_speed = SpeedModel(world.params, (event,), t_sep)
                    shocked = simulate(trial, world, shocked_speed)
                    if shocked.feasible or "energy_reserve" not in shocked.violations:
                        continue
                    if not _another_mileage_repairs(trial, new_truck.truck_id, world, shocked_speed):
                        continue
                    return trial, (event,)
    return None


def _another_mileage_repairs(plan: Plan, truck_id: int, world: World, speed) -> bool:
    """同一放飞段上换一个连续里程能否把余电修回可行。只给紧电量样例用。"""
    truck = next(item for item in plan.trucks if item.truck_id == truck_id)
    if not truck.sorties:
        return False
    sortie = truck.sorties[-1]
    origin = world.depot_node if sortie.launch_leg == 0 else world.customers[truck.stops[sortie.launch_leg - 1].customer_id].node
    dest = world.customers[truck.stops[sortie.launch_leg].customer_id].node
    path = shortest_path(world.network, origin, dest, 0.0, speed)
    if not path.ok:
        return False
    for arc_id in path.arcs:
        arc = world.network.arcs[arc_id]
        for fraction in (0.1, 0.3, 0.5, 0.7, 0.9):
            mileage = arc.length_m * fraction
            if arc_id == sortie.launch_arc and abs(mileage - sortie.launch_mileage) <= 1.0:
                continue
            edited = []
            for item in truck.sorties:
                if item is sortie:
                    edited.append(Sortie(item.drone_slot, list(item.customers), item.launch_leg, arc_id, mileage, item.recovery_index, item.swap_before))
                else:
                    edited.append(item)
            replacement = TruckRoute(truck.truck_id, list(truck.stops), edited, dict(truck.waits))
            trial = Plan(plan.method, plan.instance, plan.seed, [replacement if t.truck_id == truck_id else t for t in plan.trucks])
            if simulate(trial, world, speed).feasible:
                return True
    return False
