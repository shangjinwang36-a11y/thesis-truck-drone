"""接机点规则。

会合点只能是客户点，不能是仓库，也不能是路段中途。
只要所属卡车还没有真正完成进库（depot_in），就可以把接机改约到
已经访问过的客户点，或尚未访问的客户点；必要时为接机再插入一次
额外停靠，然后再回库。已放飞航次只由所属卡车回收，禁止跨车。
"""

from __future__ import annotations

from copy import deepcopy
from dataclasses import dataclass

from .plan import Plan, Sortie, Stop, TruckRoute, World
from .simulate import SimResult


@dataclass(frozen=True)
class RecoveryTarget:
    """一个合法的接机方案：落在已有客户停靠上，或在某次停靠之后插入一次客户停靠。"""

    kind: str
    customer_id: int
    index: int | None = None
    insert_after: int | None = None


def assigned_customer_ids(truck: TruckRoute) -> set[int]:
    return set(truck.assigned_customers())


def remap_index_after_insert(index: int, insert_after: int) -> int:
    return index + 1 if index > insert_after else index


def remap_sorties_after_insert(sorties: list[Sortie], insert_after: int) -> list[Sortie]:
    """在 insert_after 之后插入一个停靠。下标大于 insert_after 的放飞段和接机点后移。"""
    updated = []
    for sortie in sorties:
        updated.append(
            Sortie(
                sortie.drone_slot,
                list(sortie.customers),
                remap_index_after_insert(sortie.launch_leg, insert_after),
                sortie.launch_arc,
                sortie.launch_mileage,
                remap_index_after_insert(sortie.recovery_index, insert_after),
                sortie.swap_before,
            )
        )
    return updated


def remap_waits_after_insert(waits: dict[int, float], insert_after: int) -> dict[int, float]:
    shifted = {}
    for key, value in waits.items():
        if key < 0:
            shifted[key] = value
        elif key > insert_after:
            shifted[key + 1] = value
        else:
            shifted[key] = value
    return shifted


def remap_waits_after_remove(waits: dict[int, float], removed: int) -> dict[int, float]:
    shifted = {}
    for key, value in waits.items():
        if key < 0:
            shifted[key] = value
        elif key == removed:
            continue
        elif key > removed:
            shifted[key - 1] = value
        else:
            shifted[key] = value
    return shifted


def insert_customer_stop(stops: list[Stop], insert_after: int, customer_id: int, ground: bool = False) -> list[Stop]:
    new_stops = list(stops)
    new_stops.insert(insert_after + 1, Stop(customer_id, ground))
    return new_stops


def truck_entered_depot(result: SimResult | None, truck_id: int, t_now: float) -> bool:
    """真正进库：该车 depot_in 到站时刻已经到达或过去。"""
    if result is None:
        return False
    for tr in result.traces:
        if tr.truck_id == truck_id and tr.kind == "depot_in" and tr.arrival_s <= t_now + 1e-6:
            return True
    return False


def recovery_already_done(result: SimResult | None, truck: TruckRoute, sortie: Sortie, t_now: float) -> bool:
    """这架航次是否已经在某个已完成的停靠上接回。离开接机站但没有接回时，允许再改约到更后的客户点。"""
    if result is None:
        return False
    rec = sortie.recovery_index
    for tr in result.traces:
        if tr.truck_id != truck.truck_id or tr.kind != "customer":
            continue
        if tr.stop_index is not None and tr.stop_index != rec:
            continue
        if tr.stop_index is None and tr.customer_id != truck.stops[rec].customer_id if 0 <= rec < len(truck.stops) else True:
            continue
        matched = [w for w in tr.window if w.get("drone_slot") == sortie.drone_slot]
        if not matched:
            if tr.departure_s <= t_now + 1e-6:
                return False
            continue
        start = matched[0]["r"]
        if start <= t_now + 1e-6:
            return True
    return False


def first_open_stop_index(truck: TruckRoute, result: SimResult | None, t_now: float) -> int:
    """尚未离开的第一个停靠下标；若已离开全部客户点但仍未进库，返回 len(stops)。"""
    if result is None:
        return 0
    departed = set()
    for tr in result.traces:
        if tr.truck_id != truck.truck_id or tr.kind != "customer":
            continue
        if tr.departure_s <= t_now + 1e-6:
            if tr.stop_index is not None:
                departed.add(tr.stop_index)
            else:
                for index, stop in enumerate(truck.stops):
                    if stop.customer_id == tr.customer_id and index not in departed:
                        departed.add(index)
                        break
    for index in range(len(truck.stops)):
        if index not in departed:
            return index
    return len(truck.stops)


def iter_recovery_targets(
    truck: TruckRoute,
    world: World,
    min_index: int = 0,
    allow_insert: bool = True,
    limit: int | None = None,
) -> list[RecoveryTarget]:
    """枚举本车合法接机方案。不会产生仓库会合点，也不会改到他车客户。"""
    owned = assigned_customer_ids(truck)
    owned = {cid for cid in owned if cid in world.customers}
    if not owned and truck.stops:
        owned = {stop.customer_id for stop in truck.stops if stop.customer_id in world.customers}
    targets: list[RecoveryTarget] = []
    seen: set[tuple] = set()

    def add(target: RecoveryTarget) -> None:
        if target.customer_id not in world.customers:
            return
        if target.customer_id not in owned and target.customer_id not in {s.customer_id for s in truck.stops}:
            return
        if target.kind == "existing":
            key = ("existing", target.index)
        else:
            key = ("insert", target.insert_after, target.customer_id)
        if key in seen:
            return
        seen.add(key)
        targets.append(target)

    for index, stop in enumerate(truck.stops):
        if index < min_index:
            continue
        if stop.customer_id not in world.customers:
            continue
        add(RecoveryTarget("existing", stop.customer_id, index=index))

    if allow_insert:
        anchors = []
        if truck.stops:
            last = len(truck.stops) - 1
            # 队尾之后插入：车已开始回库、尚未进库时，也可绕去一个客户点。
            anchors.append(last)
            if 0 <= min_index <= last and min_index not in anchors:
                anchors.append(min_index)
        else:
            anchors.append(-1)

        # 已访问（当前停靠下标 < min_index）和尚未访问的所属客户都可以作为插入点。
        ordered = []
        visited = [stop.customer_id for stop in truck.stops[: max(0, min_index)] if stop.customer_id in owned]
        later = [stop.customer_id for stop in truck.stops[max(0, min_index) :] if stop.customer_id in owned]
        rest = [cid for cid in owned if cid not in visited and cid not in later]
        for cid in visited + later + rest:
            if cid not in ordered:
                ordered.append(cid)

        for insert_after in anchors:
            if truck.stops and insert_after < min_index:
                # 插入后的新下标必须 >= min_index，且不能改写放飞段。
                if insert_after + 1 < min_index:
                    continue
            for cid in ordered:
                if insert_after >= 0 and insert_after < len(truck.stops):
                    if truck.stops[insert_after].customer_id == cid:
                        continue
                if insert_after + 1 < len(truck.stops) and truck.stops[insert_after + 1].customer_id == cid:
                    # 与下一站相同则不必再插一次相邻重复。
                    continue
                add(RecoveryTarget("insert", cid, insert_after=insert_after))

    if limit is not None:
        return targets[:limit]
    return targets


def apply_recovery(
    plan: Plan,
    truck_id: int,
    sortie: Sortie,
    target: RecoveryTarget,
    world: World,
    rebind,
    speed,
    deadline: float | None = None,
    keep_launch: bool = False,
) -> Plan | None:
    """按目标改写一架航次的接机点。keep_launch 为真时保留原放飞弧和里程（已放飞航次）。"""
    if target.customer_id not in world.customers:
        return None
    trial = deepcopy(plan)
    truck = next((item for item in trial.trucks if item.truck_id == truck_id), None)
    if truck is None:
        return None
    owned = set(truck.assigned_customers()) | {stop.customer_id for stop in truck.stops}
    if target.customer_id not in owned:
        return None
    current = None
    for item in truck.sorties:
        if item.drone_slot == sortie.drone_slot and list(item.customers) == list(sortie.customers):
            current = item
            break
    if current is None:
        return None
    if target.kind == "existing":
        if target.index is None or not 0 <= target.index < len(truck.stops):
            return None
        if truck.stops[target.index].customer_id != target.customer_id:
            return None
        new_recovery = target.index
        if new_recovery < current.launch_leg:
            return None
        current.recovery_index = new_recovery
        waits = dict(truck.waits)
        stops = list(truck.stops)
        sorties = list(truck.sorties)
    elif target.kind == "insert":
        insert_after = target.insert_after
        if insert_after is None:
            return None
        if insert_after < -1 or insert_after >= len(truck.stops):
            return None
        if truck.stops and insert_after < current.launch_leg:
            return None
        stops = insert_customer_stop(truck.stops, insert_after, target.customer_id, ground=False)
        sorties = remap_sorties_after_insert(truck.sorties, insert_after)
        waits = remap_waits_after_insert(truck.waits, insert_after)
        new_recovery = insert_after + 1
        for item in sorties:
            if item.drone_slot == current.drone_slot and list(item.customers) == list(current.customers):
                item.recovery_index = new_recovery
                current = item
                break
        else:
            return None
        if current.launch_leg > current.recovery_index:
            return None
    else:
        return None

    if current.recovery_index < 0 or current.recovery_index >= len(stops):
        return None
    if stops[current.recovery_index].customer_id not in world.customers:
        return None
    if keep_launch:
        rebound = sorties
    else:
        rebound = rebind(world, stops, sorties, speed, deadline)
        if rebound is None:
            return None
    replacement = TruckRoute(truck.truck_id, stops, rebound, waits)
    stored_bans = getattr(truck, "leg_bans", None)
    if stored_bans:
        # 在线换路写入的分段禁弧要跟着停靠下标一起平移；被插入点切开的那一段不继承。
        shifted = {}
        for leg, arcs in stored_bans.items():
            if target.kind == "insert" and target.insert_after is not None:
                cut = target.insert_after + 1
                if leg == cut:
                    continue
                leg = leg + 1 if leg > cut else leg
            shifted[leg] = tuple(arcs)
        replacement.leg_bans = shifted
    trucks = [replacement if item.truck_id == truck_id else item for item in trial.trucks]
    return Plan(trial.method, trial.instance, trial.seed, trucks)
