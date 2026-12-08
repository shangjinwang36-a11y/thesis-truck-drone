"""班前计划的数据结构。搜索变量是客户顺序和车机分工，不是路网上的离散点。"""

from __future__ import annotations

from dataclasses import dataclass, field

from .network import Network
from .params import Params
from .solomon import MassScale, SolomonInstance


@dataclass
class Customer:
    ident: int
    x: float
    y: float
    demand: int
    mass_kg: float
    node: int


@dataclass
class World:
    params: Params
    network: Network
    instance_name: str
    seed: int
    customers: dict[int, Customer]
    depot_node: int
    depot_xy: tuple[float, float]
    n_trucks: int
    n_drones: int
    scale: MassScale

    def mass(self, ident: int) -> float:
        return self.customers[ident].mass_kg


@dataclass
class Sortie:
    drone_slot: int
    customers: list[int]
    launch_leg: int
    launch_arc: int
    launch_mileage: float
    recovery_index: int
    swap_before: bool = False


@dataclass
class Stop:
    customer_id: int
    ground: bool = True


@dataclass
class TruckRoute:
    truck_id: int
    stops: list[Stop]
    sorties: list[Sortie] = field(default_factory=list)
    waits: dict[int, float] = field(default_factory=dict)

    def assigned_customers(self) -> list[int]:
        ids = [s.customer_id for s in self.stops if s.ground]
        for sortie in self.sorties:
            ids.extend(sortie.customers)
        return ids


def retarget_sorties_after_stop_removal(
    sorties: list[Sortie], removed: int, new_stop_count: int
) -> list[Sortie] | None:
    """从停靠表删掉下标 removed 之后，改写已有航次的放飞段和接机下标。

    接机必须仍落在这辆车剩下的客户点上。删掉的若正是某航次的接机点，
    就改到紧随其后的客户；后面没有客户点时返回 None，不把接机改到车场。
    """
    if new_stop_count < 0:
        return None
    updated: list[Sortie] = []
    for sortie in sorties:
        recovery = sortie.recovery_index
        launch = sortie.launch_leg
        if recovery == removed:
            if removed >= new_stop_count:
                return None
            recovery = removed
        elif recovery > removed:
            recovery -= 1
        if launch > removed:
            launch -= 1
        elif launch == removed:
            launch = recovery
        if launch > recovery:
            launch = recovery
        if launch < 0:
            launch = 0
        if not 0 <= recovery < new_stop_count:
            return None
        updated.append(
            Sortie(
                sortie.drone_slot,
                list(sortie.customers),
                launch,
                sortie.launch_arc,
                sortie.launch_mileage,
                recovery,
                sortie.swap_before,
            )
        )
    return updated


@dataclass
class Plan:
    method: str
    instance: str
    seed: int
    trucks: list[TruckRoute]

    def all_customers(self) -> list[int]:
        ids: list[int] = []
        for truck in self.trucks:
            ids.extend(truck.assigned_customers())
        return ids

    def signature(self) -> tuple:
        return tuple(tuple(truck.assigned_customers()) for truck in self.trucks)


def world_from_instance(instance: SolomonInstance, network: Network, scale: MassScale, params: Params, seed: int) -> World:
    customers = {}
    for row in instance.customers:
        access = network.access[f"c{row.ident}"]
        # 客户点 = 接入表上的里程点。投递和接机都用这个坐标。
        ax, ay = network.nodes[access.node]
        customers[row.ident] = Customer(
            ident=row.ident,
            x=ax,
            y=ay,
            demand=row.demand,
            mass_kg=scale.k * row.demand,
            node=access.node,
        )
    depot = network.access["depot"]
    n_trucks, n_drones = params.fleet_for(instance.n_customers)
    return World(
        params=params,
        network=network,
        instance_name=instance.name,
        seed=seed,
        customers=customers,
        depot_node=depot.node,
        depot_xy=network.nodes[depot.node],
        n_trucks=n_trucks,
        n_drones=n_drones,
        scale=scale,
    )
